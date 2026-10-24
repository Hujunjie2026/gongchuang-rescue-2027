/**
 * @file log.c
 * @brief 调试日志的实现：环形缓冲区 + USART1 TX DMA（DMA2 Stream7），接口说明见 log.h。
 *
 * 数据流：
 *   任务调用 log_printf() → 在自己栈上格式化 → 拿互斥锁，整条拷进环形缓冲区 → 若 DMA 空闲就启动发送
 *   DMA 发完一段 → HAL_UART_TxCpltCallback()（中断，uart_cb.c）→ log_on_tx_cplt_from_isr()
 *   → 释放这一段 → 若还有数据就接着发下一段
 *
 * 并发约定：
 *   - head（写入位置）只由持有互斥锁的任务修改；
 *   - tail（发送起点）和 dma_len（正在发送的长度）只在「中断」或「任务的临界区」里修改，
 *     临界区会屏蔽优先级 5–15 的中断（FreeRTOSConfig.h configMAX_SYSCALL_INTERRUPT_PRIORITY = 5），
 *     USART1 和 DMA2 Stream7 的中断优先级都是 5（usart.c、dma.c），所以两边不会同时改。
 *   - DMA 正在读的区间 [tail, tail+dma_len) 在发完之前不会被释放，任务写入不会覆盖它。
 */
#include "log.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "cmsis_os.h"
#include "FreeRTOS.h"
#include "task.h"
#include "usart.h"

/** 发送环形缓冲区大小（字节）。115200 bps 约 11.5 KB/s，2 KB 能缓住约 180 ms 的突发输出，
 *  上电自检的全部输出（< 1 KB）一次放得下 */
#define LOG_RING_SIZE 2048u

/** 缓冲区满时最多等多久（ms）让 DMA 腾出空间，超时就丢弃本条，避免打印把任务卡死 */
#define LOG_WAIT_MS 100u

static uint8_t ring[LOG_RING_SIZE];
/** 下一个写入位置，取值 0..LOG_RING_SIZE-1，只由持锁任务修改 */
static volatile size_t head;
/** 下一个要发送的位置，取值 0..LOG_RING_SIZE-1，只在中断或临界区里修改 */
static volatile size_t tail;
/** 正在由 DMA 发送的字节数，0 表示 DMA 空闲 */
static volatile size_t dma_len;
/** 累计丢弃的日志条数 */
static volatile uint32_t dropped;

static osMutexId_t log_mutex;
static const osMutexAttr_t log_mutex_attr = {
    .name = "log",
    .attr_bits = osMutexPrioInherit, // 优先级继承：低优先级任务持锁时不会长时间挡住高优先级任务
};

/**
 * @brief 环形缓冲区里还能写入多少字节。
 * @return 空闲字节数，0..LOG_RING_SIZE-1
 *
 * 故意少用一个字节，用 head == tail 表示「空」，不用额外的计数器区分空和满。
 * 任务里调用；tail 可能被中断推进，但只会让空闲变多，读到旧值是安全的（偏保守）。
 */
static size_t ring_free(void)
{
    size_t used = (head + LOG_RING_SIZE - tail) % LOG_RING_SIZE;
    return LOG_RING_SIZE - 1u - used;
}

/**
 * @brief 如果还有待发数据，就启动下一段 DMA 发送。
 *
 * 调用约束：只能在 USART1 中断里或者任务的临界区里调用（见文件头的并发约定），且 dma_len 必须为 0。
 * 每次只发一段连续内存：数据跨过缓冲区末尾时先发到末尾，剩下的在下一次完成中断里再发。
 */
static void start_next_chunk(void)
{
    size_t h = head;
    size_t t = tail;
    if (h == t)
    {
        return; // 没有待发数据，DMA 保持空闲
    }
    size_t len = (h > t) ? (h - t) : (LOG_RING_SIZE - t);
    dma_len = len;
    // LOG_RING_SIZE = 2048 < 65535，长度强转 uint16_t 不会截断
    if (HAL_UART_Transmit_DMA(&huart1, &ring[t], (uint16_t)len) != HAL_OK)
    {
        // 启动失败（外设忙或出错）：标回空闲。重试由 kick_dma() 负责——
        // 每次入队后、以及等待缓冲区腾空间的循环里都会再调用它，所以不会一直卡住
        dma_len = 0;
    }
}

/**
 * @brief 从任务里「踢」一下 DMA：空闲就启动发送，正在发送就什么也不做。
 *
 * 只能在任务里调用（使用 FreeRTOS 临界区），临界区防止和完成中断同时去启动 DMA。
 */
static void kick_dma(void)
{
    taskENTER_CRITICAL();
    if (dma_len == 0)
    {
        start_next_chunk();
    }
    taskEXIT_CRITICAL();
}

void log_init(void)
{
    log_mutex = osMutexNew(&log_mutex_attr);
}

int log_printf(const char *fmt, ...)
{
    char buf[LOG_LINE_MAX];
    va_list ap;

    // 先在调用者自己的栈上格式化，不持锁，多个任务的格式化可以并行
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof buf, fmt, ap);
    va_end(ap);
    if (n <= 0)
    {
        return 0;
    }
    // vsnprintf 返回的是「完整输出应有的长度」，超长时只发实际写进 buf 的部分
    size_t len = ((size_t)n < sizeof buf) ? (size_t)n : sizeof buf - 1u;

    osMutexAcquire(log_mutex, osWaitForever);

    // 等 DMA 腾出足够空间放下整条；整条放不下宁可丢掉，也不拆成两半和别的任务交错。
    // 每轮都踢一下 DMA：万一上次启动失败、DMA 处于空闲，这里会把它重新启动，空间才会腾出来
    uint32_t waited_ms = 0;
    while (ring_free() < len)
    {
        if (waited_ms >= LOG_WAIT_MS)
        {
            dropped++;
            osMutexRelease(log_mutex);
            return 0;
        }
        kick_dma();
        osDelay(1);
        waited_ms++;
    }

    // 拷进环形缓冲区，跨过末尾时分两段拷
    size_t h = head;
    size_t first = LOG_RING_SIZE - h;
    if (first > len)
    {
        first = len;
    }
    memcpy(&ring[h], buf, first);
    memcpy(&ring[0], buf + first, len - first);
    // 数据内存屏障：ring 不是 volatile，C 语言不保证 memcpy 的写入早于下面对 head 的写入；
    // __DMB() 同时是编译器屏障和 CPU 屏障，保证中断/DMA 看到 head 变化时数据已经写进 ring
    __DMB();
    head = (h + len) % LOG_RING_SIZE;

    osMutexRelease(log_mutex);

    kick_dma();
    return (int)len;
}

uint32_t log_dropped_count(void)
{
    return dropped;
}

void log_on_tx_cplt_from_isr(void)
{
    // 刚发完的这一段可以释放了，接着发下一段（如果有）
    tail = (tail + dma_len) % LOG_RING_SIZE;
    dma_len = 0;
    start_next_chunk();
}

void log_on_uart_error_from_isr(void)
{
    // HAL 在发送 DMA 出错时会把 gState 复位为 READY；此时若本模块仍认为在发送，
    // 就把 dma_len 清零并从同一个 tail 重新发送，否则日志会永远停住
    if (huart1.gState == HAL_UART_STATE_READY && dma_len != 0)
    {
        dma_len = 0;
        start_next_chunk();
    }
}
