/**
 * @file uart_rx.c
 * @brief 多串口接收的实现：每口 HAL_UARTEx_ReceiveToIdle_DMA 循环接收，接口说明见 uart_rx.h。
 *
 * 循环 DMA 不停地把字节写进该口的 dma_buf，HAL 在三种时机回调 HAL_UARTEx_RxEventCallback(huart, pos)
 * （经 uart_cb.c 转到 uart_rx_on_event_from_isr）：
 *   - 半满（HT）：pos = DMA 缓冲区长度 / 2
 *   - 写满一圈（TC）：pos = DMA 缓冲区长度
 *   - 线路空闲（IDLE，对方停发约 1 个字节时间）：pos = DMA 当前写到的位置；
 *     若 IDLE 紧跟在 TC 之后，HAL 会再报一次 pos = 缓冲区长度
 *     （见 stm32f4xx_hal_uart.c HAL_UART_IRQHandler 中 "If DMA is in Circular mode, Idle event ..." 一段）
 * pos 是「DMA 已经写到哪里」，每口记住上次处理到的位置 last_pos，每次只把 [last_pos, pos) 这段新数据
 * 推进流缓冲区。last_pos 取值 0..缓冲区长度，**不把「缓冲区长度」归零**，这样 TC 之后重复报的
 * pos = 缓冲区长度 会被识别为「没有新数据」，不会把整圈旧数据再交一遍。
 *
 * 缓冲区大小按各口的数据率选（每口一行，见 rx_ports[]）：DMA 半满中断的间隔要远大于中断处理时间，
 * 流缓冲区要能缓住读取任务一次较长的停顿。
 */
#include "uart_rx.h"

#include "FreeRTOS.h"
#include "stream_buffer.h"
#include "task.h"
#include <string.h>

/** 单次等待上限（ms），使已阻塞的唯一读者在 ISR 重启失败且无新字节时仍能重试。 */
#define UART_RX_RECHECK_MS 50u

/** 一个串口实例的全部状态 */
typedef struct
{
    UART_HandleTypeDef *huart;   /**< HAL 句柄，启动时由 uart_port_handle() 填入 */
    uint8_t *dma_buf;            /**< DMA 循环接收缓冲区（静态分配） */
    uint16_t dma_size;           /**< dma_buf 长度（字节） */
    size_t stream_size;          /**< 流缓冲区大小（字节），启动时从 FreeRTOS 堆分配 */
    StreamBufferHandle_t stream; /**< 首次分配后保留，DMA 启动失败时复用 */
    volatile bool started;       /**< DMA 启动成功后才接收回调，重启失败时允许任务重试 */
    volatile uint16_t last_pos;  /**< 上次已推进流缓冲区的位置，0..dma_size，只在该口的中断里修改 */
    uart_rx_stats_t stats;       /**< ISR 或任务临界区内更新 */
    bool retry_pending;          /**< 仅错误回调启动失败才允许读者代为重试 */
    bool gap_pending;            /**< 最近一次断点尚未越过 */
    uint32_t gap_offset;         /**< 最近一次断点前累计入队字节数（模 2^32） */
    uint32_t consumed;           /**< 唯一读者累计出队字节数，同一坐标系 */
} rx_port_t;

/*
 * 各口 DMA 缓冲区。大小的依据（每字节 10 位：起始 + 8 数据 + 停止）：
 *   USART1 115200 bps ≈ 11.5 kB/s：256 B 约 22 ms 一圈，半满中断约 11 ms 一次，命令行足够
 *   USART2 921600 bps ≈ 92 kB/s：1024 B 约 11 ms 一圈，半满中断约 5.5 ms 一次
 *   USART3 115200 bps：线速上限 11.5 kB/s，256 B 约 22 ms 一圈。待核实: HWT101 输出帧长与帧种类，
 *     第 10 项查官方协议后复核（维特协议一帧 11 字节，500 Hz 下两种帧约 11 kB/s，接近线速）
 *   UART4/USART6 921600 bps：待核实: DTS6012M 帧长，目前只有社区驱动库的 23 字节/帧、100 Hz ≈ 2.3 kB/s
 *     （INDEX.md 注明以官方手册为准）；按 921600 的线速，256 B 约 2.8 ms 一圈
 */
static uint8_t dma_buf1[256];
static uint8_t dma_buf2[1024];
static uint8_t dma_buf3[256];
static uint8_t dma_buf4[256];
static uint8_t dma_buf6[256];

/** 实例表，按 uart_port_t 索引。流缓冲区大小：USART2 能缓住约 44 ms 的满速数据，其余口约 2–4 圈 DMA */
static rx_port_t rx_ports[UART_PORT_COUNT] = {
    [UART_PORT_1] = {.dma_buf = dma_buf1, .dma_size = sizeof dma_buf1, .stream_size = 512u},
    [UART_PORT_2] = {.dma_buf = dma_buf2, .dma_size = sizeof dma_buf2, .stream_size = 4096u},
    [UART_PORT_3] = {.dma_buf = dma_buf3, .dma_size = sizeof dma_buf3, .stream_size = 1024u},
    [UART_PORT_4] = {.dma_buf = dma_buf4, .dma_size = sizeof dma_buf4, .stream_size = 1024u},
    [UART_PORT_6] = {.dma_buf = dma_buf6, .dma_size = sizeof dma_buf6, .stream_size = 1024u},
};

/**
 * @brief 按 HAL 句柄找到本模块的实例。
 * @param huart HAL 句柄
 * @return 对应实例；不是本模块管理的口、或该口还没启动返回 NULL
 *
 * 在中断里调用；查表见 uart_port_from_handle()。
 */
static rx_port_t *find_port(const UART_HandleTypeDef *huart)
{
    uart_port_t port;
    if (!uart_port_from_handle(huart, &port) || !rx_ports[port].started)
    {
        return NULL;
    }
    return &rx_ports[port];
}

/**
 * @brief 启动（或重启）一个口的循环 DMA 接收。
 * @param p 实例
 * @return DMA 启动成功返回 true
 *
 * 任务调用时须屏蔽优先级 5 的串口与 DMA 中断；同优先级的错误回调可直接调用。
 */
static bool start_dma(rx_port_t *p)
{
    DMA_HandleTypeDef *dma = p->huart->hdmarx;
    // 同时检查 HAL 所有权和硬件 EN；事务未结束时保留 DMA 写位置，由所有者继续。
    if (p->huart->Instance == NULL || p->huart->RxState != HAL_UART_STATE_READY ||
        dma == NULL || dma->Instance == NULL || dma->State != HAL_DMA_STATE_READY ||
        (dma->Instance->CR & DMA_SxCR_EN) != 0u)
    {
        return false;
    }
    if (HAL_UARTEx_ReceiveToIdle_DMA(p->huart, p->dma_buf, p->dma_size) != HAL_OK)
    {
        return false;
    }
    p->last_pos = 0; // 新 DMA 从头写，调用方已与同口 RX 回调互斥。
    p->started = true;
    if (p->retry_pending)
    {
        p->stats.task_recoveries++;
        p->retry_pending = false;
    }
    return true;
}

/** @brief 标记流中断点。p 为当前端口，仅在同优先级 ISR 或任务临界区内调用。 */
static void mark_gap(rx_port_t *p)
{
    // 入队数 = 尝试推送数减未入队数；多次中断合并至最近断点，只交付其后的连续后缀。
    p->gap_offset = p->stats.rx_bytes - p->stats.dropped_bytes;
    p->gap_pending = true;
    p->stats.gaps++;
}

/**
 * @brief 在中断里把一段新数据推进流缓冲区。
 * @param p     实例（stream 已确认不为 NULL）
 * @param data  数据起点（dma_buf 内）
 * @param len   字节数，可以为 0
 * @param woken 输出：是否唤醒了更高优先级的任务，交给 portYIELD_FROM_ISR
 *
 * 只能在中断里调用。流缓冲区放不下的部分直接丢弃并计数（上层协议有序号和 CRC，会发现丢失）。
 */
static void push_from_isr(rx_port_t *p, const uint8_t *data, size_t len, BaseType_t *woken)
{
    if (len == 0)
    {
        return;
    }
    size_t sent = xStreamBufferSendFromISR(p->stream, data, len, woken);
    p->stats.rx_bytes += (uint32_t)len;
    p->stats.dropped_bytes += (uint32_t)(len - sent);
    if (sent != len)
    {
        mark_gap(p); // 可入队的前缀在断点之前，余下字节已丢失。
    }
}

bool uart_rx_start(uart_port_t port)
{
    UART_HandleTypeDef *huart = uart_port_handle(port);
    if (huart == NULL || huart->Instance == NULL || huart->hdmarx == NULL || huart->hdmarx->Instance == NULL)
    {
        return false; // 编号无效或该口没有在 .ioc 配置
    }
    rx_port_t *p = &rx_ports[port];
    // 每口有唯一启动任务。只分配一次，HAL 暂忙或失败后继续使用同一缓冲区。
    if (p->stream == NULL)
    {
        p->huart = huart;
        p->stream = xStreamBufferCreate(p->stream_size, 1); // 收到一个字节即可唤醒读者
        if (p->stream == NULL)
        {
            return false;
        }
    }
    // 将 HAL 启动与状态发布放在同一临界区，避免首个 IDLE 或错误回调抢先读到旧状态。
    taskENTER_CRITICAL();
    bool ready = p->started || start_dma(p);
    taskEXIT_CRITICAL();
    return ready;
}

bool uart_rx_set_baud(uart_port_t port, uint32_t baud)
{
    // 已分配流的端口允许重新配置，前次 HAL 初始化失败时也能在这里恢复。
    if ((unsigned)port >= UART_PORT_COUNT || rx_ports[port].stream == NULL)
    {
        return false;
    }
    rx_port_t *p = &rx_ports[port];
    // 配置期间忽略旧传输的回调，避免 ISR 在中止或改波特率时重新启动 DMA。
    taskENTER_CRITICAL();
    p->started = false;
    p->retry_pending = false;
    mark_gap(p);
    taskEXIT_CRITICAL();
    // 先停收发（阻塞式中止，DMA 也停），再按新波特率重新初始化外设（已初始化过，HAL_UART_Init 不会重做 MspInit）
    if (HAL_UART_Abort(p->huart) != HAL_OK)
    {
        return false;
    }
    p->huart->Init.BaudRate = baud;
    if (HAL_UART_Init(p->huart) != HAL_OK)
    {
        return false;
    }
    // 旧波特率下收到的字节没有意义，清掉；调用方是唯一读者，此刻没有在等，可以复位流缓冲区
    taskENTER_CRITICAL();
    (void)xStreamBufferReset(p->stream);
    p->consumed = p->gap_offset;
    taskEXIT_CRITICAL();
    return uart_rx_start(port);
}

size_t uart_rx_read(uart_port_t port, uint8_t *buf, size_t cap, uint32_t timeout_ms)
{
    return uart_rx_read_with_gap(port, buf, cap, timeout_ms, NULL);
}

/** @brief 有界等待并按本次交付位置报告缺口；参数及唯一读者约束见 uart_rx.h。 */
size_t uart_rx_read_with_gap(uart_port_t port, uint8_t *buf, size_t cap, uint32_t timeout_ms, bool *gap)
{
    if (gap != NULL)
    {
        *gap = false;
    }
    if ((unsigned)port >= UART_PORT_COUNT || rx_ports[port].stream == NULL || buf == NULL || cap == 0u)
    {
        return 0;
    }
    rx_port_t *p = &rx_ports[port];
    const TickType_t begin = xTaskGetTickCount();
    const TickType_t budget = (TickType_t)((uint64_t)timeout_ms * configTICK_RATE_HZ / 1000u);
    const TickType_t slice = pdMS_TO_TICKS(UART_RX_RECHECK_MS);
    for (;;)
    {
        // 每次仅恢复本口已明确中止的接收；流分配、波特率配置均由显式入口负责。
        taskENTER_CRITICAL();
        if (!p->started && !p->retry_pending)
        {
            taskEXIT_CRITICAL();
            return 0; // 首次显式启动或重配置未完成，不接管其他所有者。
        }
        if (p->retry_pending)
        {
            (void)start_dma(p);
        }
        taskEXIT_CRITICAL();
        TickType_t wait = slice;
        if (timeout_ms != UINT32_MAX)
        {
            const TickType_t elapsed = xTaskGetTickCount() - begin;
            const TickType_t left = elapsed < budget ? budget - elapsed : 0;
            if (left < wait)
            {
                wait = left;
            }
        }
        size_t n = xStreamBufferReceive(p->stream, buf, cap, wait);
        size_t skip = 0;
        bool crossed = false;
        // 复制期间也可能发生错误；以最新断点剔除旧前缀，防止一次返回拼接两代数据。
        taskENTER_CRITICAL();
        if (p->gap_pending)
        {
            const uint32_t old = p->gap_offset - p->consumed;
            skip = old < n ? old : n;
            if (old <= n)
            {
                crossed = true;
                p->gap_pending = false;
            }
        }
        p->consumed += (uint32_t)n;
        taskEXIT_CRITICAL();
        if (gap != NULL)
        {
            *gap = crossed;
        }
        if (skip != 0 && skip < n)
        {
            memmove(buf, buf + skip, n - skip);
        }
        if (n > skip || (gap != NULL && crossed) ||
            (timeout_ms != UINT32_MAX && xTaskGetTickCount() - begin >= budget))
        {
            return n - skip;
        }
    }
}

void uart_rx_get_stats(uart_port_t port, uart_rx_stats_t *out)
{
    if ((unsigned)port >= UART_PORT_COUNT)
    {
        *out = (uart_rx_stats_t){0};
        return;
    }
    taskENTER_CRITICAL();
    *out = rx_ports[port].stats;
    taskEXIT_CRITICAL();
}

void uart_rx_on_event_from_isr(UART_HandleTypeDef *huart, uint16_t pos)
{
    // 不是本模块管理的口、或该口还没启动：不处理，避免对 NULL 调用 FreeRTOS 函数
    rx_port_t *p = find_port(huart);
    if (p == NULL)
    {
        return;
    }
    BaseType_t woken = pdFALSE;
    uint16_t last = p->last_pos;

    if (pos > last)
    {
        // 常见情况：DMA 从上次位置往后写了一段，没有绕回
        push_from_isr(p, &p->dma_buf[last], pos - last, &woken);
    }
    else if (pos < last)
    {
        // DMA 已经绕过缓冲区末尾：先交 [last, 末尾)，再交 [0, pos)
        push_from_isr(p, &p->dma_buf[last], p->dma_size - last, &woken);
        push_from_isr(p, &p->dma_buf[0], pos, &woken);
    }
    // pos == last：没有新数据（TC 后紧跟的 IDLE 会这样），什么也不做
    p->last_pos = pos;

    // 如果唤醒了读取任务且它优先级更高，中断返回后立即切过去
    portYIELD_FROM_ISR(woken);
}

void uart_rx_on_error_from_isr(UART_HandleTypeDef *huart)
{
    rx_port_t *p = find_port(huart);
    if (p == NULL)
    {
        return;
    }
    // 按 HAL 记下的错误位分类计数（一次回调可能同时带几种错误）
    uint32_t err = huart->ErrorCode;
    if (err & HAL_UART_ERROR_ORE)
    {
        p->stats.err_ore++;
    }
    if (err & HAL_UART_ERROR_FE)
    {
        p->stats.err_fe++;
    }
    if (err & HAL_UART_ERROR_NE)
    {
        p->stats.err_ne++;
    }
    if (err & HAL_UART_ERROR_PE)
    {
        p->stats.err_pe++;
    }
    // HAL 规定：DMA 接收模式下任何接收错误（ORE、FE、NE）都会中止接收
    // （stm32f4xx_hal_uart.c 中 "Blocking error : transfer is aborted"），不重启就再也收不到数据。
    // 只在接收确实被中止（RxState 回到 READY）时才重启；发送方向的错误也会进这里，
    // 那时 RxState 仍是 BUSY_RX，不会误重启
    if (huart->RxState == HAL_UART_STATE_READY)
    {
        p->stats.restarts++;
        p->started = false;
        mark_gap(p);
        p->retry_pending = !start_dma(p);
    }
}
