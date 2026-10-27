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

/** 一个串口实例的全部状态 */
typedef struct
{
    UART_HandleTypeDef *huart;   /**< HAL 句柄，启动时由 uart_port_handle() 填入 */
    uint8_t *dma_buf;            /**< DMA 循环接收缓冲区（静态分配） */
    uint16_t dma_size;           /**< dma_buf 长度（字节） */
    size_t stream_size;          /**< 流缓冲区大小（字节），启动时从 FreeRTOS 堆分配 */
    StreamBufferHandle_t stream; /**< 中断 → 读取任务的流缓冲区；NULL 表示还没启动，中断里什么也不做 */
    volatile uint16_t last_pos;  /**< 上次已推进流缓冲区的位置，0..dma_size，只在该口的中断里修改 */
    uart_rx_stats_t stats;       /**< 统计，只在中断里累加 */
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
    [UART_PORT_1] = {NULL, dma_buf1, sizeof dma_buf1, 512u, NULL, 0, {0}},
    [UART_PORT_2] = {NULL, dma_buf2, sizeof dma_buf2, 4096u, NULL, 0, {0}},
    [UART_PORT_3] = {NULL, dma_buf3, sizeof dma_buf3, 1024u, NULL, 0, {0}},
    [UART_PORT_4] = {NULL, dma_buf4, sizeof dma_buf4, 1024u, NULL, 0, {0}},
    [UART_PORT_6] = {NULL, dma_buf6, sizeof dma_buf6, 1024u, NULL, 0, {0}},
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
    if (!uart_port_from_handle(huart, &port) || rx_ports[port].stream == NULL)
    {
        return NULL;
    }
    return &rx_ports[port];
}

/**
 * @brief 启动（或重启）一个口的循环 DMA 接收。
 * @param p 实例
 * @return HAL_OK 表示成功
 *
 * 在任务里（首次启动）或该口的错误回调里（中断，重启）调用。
 */
static HAL_StatusTypeDef start_dma(rx_port_t *p)
{
    p->last_pos = 0; // DMA 重启后从缓冲区开头写，位置记录同步归零
    return HAL_UARTEx_ReceiveToIdle_DMA(p->huart, p->dma_buf, p->dma_size);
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
}

bool uart_rx_start(uart_port_t port)
{
    UART_HandleTypeDef *huart = uart_port_handle(port);
    if (huart == NULL)
    {
        return false; // 编号无效或该口没有在 .ioc 配置
    }
    rx_port_t *p = &rx_ports[port];
    if (p->stream != NULL)
    {
        return true; // 已经启动过
    }
    p->huart = huart;
    // 触发级别 1：收到 1 个字节就唤醒读者，命令行和链路解析都不会被攒批延迟
    StreamBufferHandle_t sb = xStreamBufferCreate(p->stream_size, 1);
    if (sb == NULL)
    {
        return false;
    }
    // 先把流缓冲区交给中断可见的变量，再启动 DMA，保证第一次中断到来时 stream 已就位
    p->stream = sb;
    return start_dma(p) == HAL_OK;
}

bool uart_rx_set_baud(uart_port_t port, uint32_t baud)
{
    if ((unsigned)port >= UART_PORT_COUNT || rx_ports[port].stream == NULL)
    {
        return false;
    }
    rx_port_t *p = &rx_ports[port];
    // 先停收发（阻塞式中止，DMA 也停），再按新波特率重新初始化外设（已初始化过，HAL_UART_Init 不会重做 MspInit）
    (void)HAL_UART_Abort(p->huart);
    p->huart->Init.BaudRate = baud;
    if (HAL_UART_Init(p->huart) != HAL_OK)
    {
        return false;
    }
    // 旧波特率下收到的字节没有意义，清掉；调用方是唯一读者，此刻没有在等，可以复位流缓冲区
    (void)xStreamBufferReset(p->stream);
    return start_dma(p) == HAL_OK;
}

size_t uart_rx_read(uart_port_t port, uint8_t *buf, size_t cap, uint32_t timeout_ms)
{
    // 该口没启动成功时不能去等一个不存在的流缓冲区；调用方会把 0 当作「没有数据」
    if ((unsigned)port >= UART_PORT_COUNT || rx_ports[port].stream == NULL)
    {
        return 0;
    }
    TickType_t ticks = (timeout_ms == UINT32_MAX) ? portMAX_DELAY : pdMS_TO_TICKS(timeout_ms);
    return xStreamBufferReceive(rx_ports[port].stream, buf, cap, ticks);
}

void uart_rx_get_stats(uart_port_t port, uart_rx_stats_t *out)
{
    if ((unsigned)port >= UART_PORT_COUNT)
    {
        *out = (uart_rx_stats_t){0};
        return;
    }
    *out = rx_ports[port].stats;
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
        start_dma(p);
    }
}
