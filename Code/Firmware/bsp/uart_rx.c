/**
 * @file uart_rx.c
 * @brief USART1 接收的实现：HAL_UARTEx_ReceiveToIdle_DMA 循环接收，接口说明见 uart_rx.h。
 *
 * 循环 DMA 不停地把字节写进 dma_buf，HAL 在三种时机回调 HAL_UARTEx_RxEventCallback(huart, pos)
 * （经 uart_cb.c 转到 uart_rx_on_event_from_isr）：
 *   - 半满（HT）：pos = RX_DMA_SIZE / 2
 *   - 写满一圈（TC）：pos = RX_DMA_SIZE
 *   - 线路空闲（IDLE，对方停发约 1 个字节时间）：pos = DMA 当前写到的位置；
 *     若 IDLE 紧跟在 TC 之后，HAL 会再报一次 pos = RX_DMA_SIZE
 *     （见 stm32f4xx_hal_uart.c HAL_UART_IRQHandler 中 "If DMA is in Circular mode, Idle event ..." 一段）
 * pos 是「DMA 已经写到哪里」，本模块记住上次处理到的位置 last_pos，每次只把 [last_pos, pos) 这段新数据
 * 推进流缓冲区。last_pos 取值 0..RX_DMA_SIZE，**不把 RX_DMA_SIZE 归零**，这样 TC 之后重复报的
 * pos = RX_DMA_SIZE 会被识别为「没有新数据」，不会把整圈旧数据再交一遍。
 */
#include "uart_rx.h"

#include "FreeRTOS.h"
#include "stream_buffer.h"
#include "usart.h"

/** DMA 循环缓冲区大小（字节）。115200 bps 下约 22 ms 写满一圈，半满中断约每 11 ms 一次，
 *  命令行任务来得及取走；也远大于一条命令的长度 */
#define RX_DMA_SIZE 256u

/** 中断与命令行任务之间的流缓冲区大小（字节），能缓住两圈 DMA 的数据 */
#define RX_STREAM_SIZE 512u

static uint8_t dma_buf[RX_DMA_SIZE];
/** 上次已经推进流缓冲区的位置，取值 0..RX_DMA_SIZE，只在 USART1/DMA 中断里修改 */
static volatile uint16_t last_pos;
/** 中断 → 命令行任务的流缓冲区；为 NULL 表示接收还没启动（或启动失败），此时中断里什么也不做 */
static StreamBufferHandle_t rx_stream;
static volatile uint32_t dropped_bytes;
static volatile uint32_t restarts;

/**
 * @brief 启动（或重启）循环 DMA 接收。
 * @return HAL_OK 表示成功
 *
 * 在任务里（首次启动）或 USART1 错误回调里（中断，重启）调用。
 */
static HAL_StatusTypeDef start_dma(void)
{
    last_pos = 0; // DMA 重启后从缓冲区开头写，位置记录同步归零
    return HAL_UARTEx_ReceiveToIdle_DMA(&huart1, dma_buf, RX_DMA_SIZE);
}

/**
 * @brief 在中断里把一段新数据推进流缓冲区。
 * @param data  数据起点（dma_buf 内）
 * @param len   字节数，可以为 0
 * @param woken 输出：是否唤醒了更高优先级的任务，交给 portYIELD_FROM_ISR
 *
 * 只能在中断里调用，且调用前已确认 rx_stream 不为 NULL。
 * 流缓冲区放不下的部分直接丢弃并计数（命令行数据丢了可以重发）。
 */
static void push_from_isr(const uint8_t *data, size_t len, BaseType_t *woken)
{
    if (len == 0)
    {
        return;
    }
    size_t sent = xStreamBufferSendFromISR(rx_stream, data, len, woken);
    dropped_bytes += (uint32_t)(len - sent);
}

bool uart_rx_start(void)
{
    // 触发级别 1：收到 1 个字节就唤醒读者，命令行响应不会被攒批延迟
    StreamBufferHandle_t sb = xStreamBufferCreate(RX_STREAM_SIZE, 1);
    if (sb == NULL)
    {
        return false;
    }
    // 先把流缓冲区交给中断可见的变量，再启动 DMA，保证第一次中断到来时 rx_stream 已就位
    rx_stream = sb;
    return start_dma() == HAL_OK;
}

size_t uart_rx_read(uint8_t *buf, size_t cap, uint32_t timeout_ms)
{
    // 接收没启动成功时不能去等一个不存在的流缓冲区；调用方会把 0 当作「没有数据」
    if (rx_stream == NULL)
    {
        return 0;
    }
    TickType_t ticks = (timeout_ms == UINT32_MAX) ? portMAX_DELAY : pdMS_TO_TICKS(timeout_ms);
    return xStreamBufferReceive(rx_stream, buf, cap, ticks);
}

uint32_t uart_rx_dropped_bytes(void)
{
    return dropped_bytes;
}

uint32_t uart_rx_restart_count(void)
{
    return restarts;
}

void uart_rx_on_event_from_isr(uint16_t pos)
{
    // 接收还没启动（或启动失败）时不处理，避免对 NULL 调用 FreeRTOS 函数
    if (rx_stream == NULL)
    {
        return;
    }
    BaseType_t woken = pdFALSE;
    uint16_t last = last_pos;

    if (pos > last)
    {
        // 常见情况：DMA 从上次位置往后写了一段，没有绕回
        push_from_isr(&dma_buf[last], pos - last, &woken);
    }
    else if (pos < last)
    {
        // DMA 已经绕过缓冲区末尾：先交 [last, 末尾)，再交 [0, pos)
        push_from_isr(&dma_buf[last], RX_DMA_SIZE - last, &woken);
        push_from_isr(&dma_buf[0], pos, &woken);
    }
    // pos == last：没有新数据（TC 后紧跟的 IDLE 会这样），什么也不做
    last_pos = pos;

    // 如果唤醒了命令行任务且它优先级更高，中断返回后立即切过去
    portYIELD_FROM_ISR(woken);
}

void uart_rx_on_error_from_isr(void)
{
    // HAL 规定：DMA 接收模式下任何接收错误（溢出 ORE、帧错误 FE、噪声 NE）都会中止接收
    // （stm32f4xx_hal_uart.c 中 "Blocking error : transfer is aborted"），不重启就再也收不到命令。
    // 只在接收确实被中止（RxState 回到 READY）且接收已经启动过时才重启；
    // 发送方向的错误也会进这里，那时 RxState 仍是 BUSY_RX，不会误重启
    if (rx_stream != NULL && huart1.RxState == HAL_UART_STATE_READY)
    {
        restarts++;
        start_dma();
    }
}
