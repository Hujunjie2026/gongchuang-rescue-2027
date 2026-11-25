/** @file test_uart_rx.c
 * @brief 执行真实 BSP 接收入口，用主机 HAL/RTOS 边界重现错误中断后 DMA 暂忙。
 * @details 依据 stm32f4xx_hal_uart.c 的 UART_EndRxTransfer 与 UART_Start_Receive_DMA。
 */
#include "uart_rx.h"
#include "hwt101_parse.h"
#include "stream_buffer.h"
#include "task.h"
#include "unity.h"
#include <string.h>

UART_HandleTypeDef huart1, huart2, huart3, huart4, huart6;
unsigned critical_depth;
static struct test_stream { uint8_t bytes[4096]; size_t used, capacity; } streams[UART_PORT_COUNT];
static DMA_Stream_TypeDef regs[UART_PORT_COUNT];
static DMA_HandleTypeDef dma[UART_PORT_COUNT];
static unsigned allocated, starts[UART_PORT_COUNT], fail_starts;
static uint8_t *buffers[UART_PORT_COUNT];
static TickType_t ticks;
static void (*during_wait)(void);
static void (*after_copy)(void);
static bool in_isr;

/** @brief 每个用例使用独立的端口以保留真实静态实例的寿命。 */
void setUp(void) { during_wait = NULL; after_copy = NULL; fail_starts = 0; }
/** @brief 检查任务和中断均已离开临界区。 */
void tearDown(void) { TEST_ASSERT_EQUAL_UINT(0, critical_depth); TEST_ASSERT_FALSE(in_isr); }
/** @brief 模拟 CubeMX 初始化指定端口，单线程。 */
static void configure(uart_port_t port)
{
    UART_HandleTypeDef *h = uart_port_handle(port);
    dma[port].Instance = &regs[port];
    dma[port].State = HAL_DMA_STATE_READY;
    h->Instance = h;
    h->hdmarx = &dma[port];
    h->RxState = HAL_UART_STATE_READY;
}
/** @brief 模拟 HAL 启动，返回配置的故障或启用 DMA；只准在 ISR 或任务临界区调用。 */
HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *h, uint8_t *buf, uint16_t len)
{
    uart_port_t port;
    TEST_ASSERT_TRUE(uart_port_from_handle(h, &port));
    TEST_ASSERT_TRUE(in_isr || critical_depth > 0);
    TEST_ASSERT_TRUE(len > 0 && h->RxState == HAL_UART_STATE_READY);
    TEST_ASSERT_EQUAL_UINT(0, regs[port].CR);
    starts[port]++;
    if (fail_starts != 0)
    {
        fail_starts--;
        return HAL_ERROR;
    }
    buffers[port] = buf;
    regs[port].CR = DMA_SxCR_EN;
    h->RxState = HAL_UART_STATE_BUSY_RX;
    return HAL_OK;
}
/** @brief 正常读取及错误恢复都不应中止正在运行的 DMA。 */
HAL_StatusTypeDef HAL_UART_Abort(UART_HandleTypeDef *h) { (void)h; TEST_FAIL(); return HAL_ERROR; }
/** @brief 正常读取及错误恢复都不应重新配置波特率。 */
HAL_StatusTypeDef HAL_UART_Init(UART_HandleTypeDef *h) { (void)h; TEST_FAIL(); return HAL_ERROR; }
/** @brief 返回模拟 RTOS tick，单位 ms。 */
TickType_t xTaskGetTickCount(void) { return ticks; }
/** @brief 为显式启动的端口分配一个有界的模拟队列。 */
StreamBufferHandle_t xStreamBufferCreate(size_t capacity, size_t trigger)
{
    TEST_ASSERT_TRUE(allocated < UART_PORT_COUNT && capacity <= sizeof streams[0].bytes && trigger == 1);
    streams[allocated].capacity = capacity;
    return &streams[allocated++];
}
/** @brief 模拟 ISR 入队，返回能容纳的字节数。 */
size_t xStreamBufferSendFromISR(StreamBufferHandle_t q, const void *buf, size_t n, BaseType_t *woken)
{
    (void)woken;
    size_t free_bytes = q->capacity - q->used;
    if (n > free_bytes) n = free_bytes;
    memcpy(q->bytes + q->used, buf, n);
    q->used += n;
    return n;
}
/** @brief 模拟任务取数。阻塞时允许中断，空队列推进等待时间，返回实际字节数。 */
size_t xStreamBufferReceive(StreamBufferHandle_t q, void *buf, size_t n, TickType_t wait)
{
    TEST_ASSERT_EQUAL_UINT(0, critical_depth);
    if (!q->used && during_wait) during_wait();
    if (!q->used) ticks += wait;
    if (n > q->used) n = q->used;
    memcpy(buf, q->bytes, n);
    memmove(q->bytes, q->bytes + n, q->used - n);
    q->used -= n;
    if (after_copy) after_copy();
    return n;
}
/** @brief 模拟显式重新配置时清空队列。 */
BaseType_t xStreamBufferReset(StreamBufferHandle_t q) { q->used = 0; return 1; }
/** @brief 模拟 HAL 因 ORE 中止本端口 RX 后进入错误回调。 */
static void rx_error(uart_port_t port)
{
    UART_HandleTypeDef *h = uart_port_handle(port);
    h->RxState = HAL_UART_STATE_READY;
    h->ErrorCode = HAL_UART_ERROR_ORE;
    regs[port].CR = 0;
    in_isr = true;
    uart_rx_on_error_from_isr(h);
    in_isr = false;
}
/** @brief 将指定 DMA 位置之前的数据作为一次 IDLE 回调交付。 */
static void idle(uart_port_t port, uint16_t pos)
{
    in_isr = true;
    uart_rx_on_event_from_isr(uart_port_handle(port), pos);
    in_isr = false;
}
/** @brief 下一次接收等待收到恢复后的第一个字节。 */
static void deliver_cli(void)
{
    TEST_ASSERT_EQUAL_UINT(3, starts[UART_PORT_1]);
    buffers[UART_PORT_1][0] = 'A';
    idle(UART_PORT_1, 1);
    during_wait = NULL;
}
/** @brief CLI 已阻塞时发生 ORE，首次重启失败且不再有 ISR 唤醒。 */
static void break_cli(void) { fail_starts = 1; rx_error(UART_PORT_1); during_wait = deliver_cli; }
/** @brief 无限期读者应能自行恢复，仅在新数据到达后完成这次字节读取。 */
static void test_blocked_cli_recovers(void)
{
    uint8_t byte = 0;
    configure(UART_PORT_1);
    TEST_ASSERT_TRUE(uart_rx_start(UART_PORT_1));
    during_wait = break_cli;
    TEST_ASSERT_EQUAL_UINT(1, uart_rx_read(UART_PORT_1, &byte, 1, UINT32_MAX));
    TEST_ASSERT_EQUAL_UINT8('A', byte);
    uart_rx_stats_t stats;
    uart_rx_get_stats(UART_PORT_1, &stats);
    TEST_ASSERT_EQUAL_UINT32(1, stats.err_ore);
    TEST_ASSERT_EQUAL_UINT32(1, stats.task_recoveries);
}

/** @brief 在读者已复制部分旧字节后打断 USART2，立即成功重启并收到新帧头。 */
static void interrupt_vision_copy(void)
{
    after_copy = NULL;
    rx_error(UART_PORT_2);
    buffers[UART_PORT_2][0] = 0xA5;
    idle(UART_PORT_2, 1);
}

/** @brief 临界区外复制期间的缺口也要截断；本次取走的旧字节不得发布。 */
static void test_gap_during_receive(void)
{
    bool gap;
    uint8_t buf[4];
    configure(UART_PORT_2);
    TEST_ASSERT_TRUE(uart_rx_start(UART_PORT_2));
    memcpy(buffers[UART_PORT_2], "old", 3);
    idle(UART_PORT_2, 3);
    after_copy = interrupt_vision_copy;
    TEST_ASSERT_EQUAL_UINT(0, uart_rx_read_with_gap(UART_PORT_2, buf, 2, 0, &gap));
    TEST_ASSERT_FALSE(gap); // 队列内还剩一个旧字节。
    TEST_ASSERT_EQUAL_UINT(1, uart_rx_read_with_gap(UART_PORT_2, buf, sizeof buf, 0, &gap));
    TEST_ASSERT_TRUE(gap);
    TEST_ASSERT_EQUAL_UINT8(0xA5, buf[0]);
    TEST_ASSERT_EQUAL_UINT(0, uart_rx_read_with_gap(UART_PORT_2, buf, sizeof buf, 0, &gap));
    TEST_ASSERT_FALSE(gap);
}

/** @brief USART3 未初始化时不能抢收；TX 方向报错时保留运行中的 RX 及 DMA 游标。 */
static void test_uninitialized_and_active(void)
{
    uint8_t buf[2];
    bool gap = true;
    unsigned before = allocated;
    TEST_ASSERT_FALSE(uart_rx_start(UART_PORT_3));
    TEST_ASSERT_EQUAL_UINT(0, uart_rx_read_with_gap(UART_PORT_3, buf, 1, UINT32_MAX, &gap));
    TEST_ASSERT_FALSE(gap);
    TEST_ASSERT_EQUAL_UINT(before, allocated);
    configure(UART_PORT_3);
    TEST_ASSERT_TRUE(uart_rx_start(UART_PORT_3));
    buffers[UART_PORT_3][0] = 1;
    idle(UART_PORT_3, 1);
    in_isr = true;
    uart_rx_on_error_from_isr(&huart3); // HAL 仍为 BUSY_RX。
    in_isr = false;
    TEST_ASSERT_TRUE(uart_rx_start(UART_PORT_3));
    buffers[UART_PORT_3][1] = 2;
    idle(UART_PORT_3, 2);
    TEST_ASSERT_EQUAL_UINT(2, uart_rx_read_with_gap(UART_PORT_3, buf, 2, 0, &gap));
    TEST_ASSERT_FALSE(gap);
    TEST_ASSERT_EQUAL_UINT8(1, buf[0]);
    TEST_ASSERT_EQUAL_UINT8(2, buf[1]);
    TEST_ASSERT_EQUAL_UINT(1, starts[UART_PORT_3]);
}

/** @brief 用真实 HWT 解码器消费两次读取，跨缺口的合法校验组合也不能生成合成航向帧。 */
static void test_hwt_decoder_handles_gap(void)
{
    // 维特协议 0x53 的零航向帧；前十字节求和得 A8。
    const uint8_t frame[] = {0x55, 0x53, 0, 0, 0, 0, 0, 0, 0, 0, 0xA8};
    if (huart3.Instance == NULL)
    {
        configure(UART_PORT_3);
    }
    TEST_ASSERT_TRUE(uart_rx_start(UART_PORT_3));
    rx_error(UART_PORT_3); // 从确定的 DMA 起点模拟第一笔读取。
    uint8_t buf[32];
    bool gap;
    hwt101_parser_t parser;
    hwt101_init(&parser);
    memcpy(buffers[UART_PORT_3], frame, 6);
    idle(UART_PORT_3, 6);
    size_t n = uart_rx_read_with_gap(UART_PORT_3, buf, sizeof buf, 0, &gap);
    TEST_ASSERT_EQUAL_UINT(6, n);
    hwt101_feed(&parser, buf, n, NULL, NULL);
    TEST_ASSERT_EQUAL_UINT32(0, parser.stats.frames);

    // 断点之后故意提供能接上旧半帧的后缀，再接一帧完整的物理样本。
    rx_error(UART_PORT_3);
    memcpy(buffers[UART_PORT_3], frame + 6, 5);
    memcpy(buffers[UART_PORT_3] + 5, frame, sizeof frame);
    idle(UART_PORT_3, 16);
    n = uart_rx_read_with_gap(UART_PORT_3, buf, sizeof buf, 0, &gap);
    TEST_ASSERT_EQUAL_UINT(16, n);
    TEST_ASSERT_TRUE(gap);
    if (gap)
    {
        hwt101_init(&parser);
    }
    hwt101_feed(&parser, buf, n, NULL, NULL);
    TEST_ASSERT_EQUAL_UINT32(1, parser.stats.frames);
}

/** @brief 未复位的 DMA EN 阻止任务重新配置；有限超时可跨 tick 回绕，另一路不受影响。 */
static void test_dts_retries_only_its_port(void)
{
    uint8_t byte;
    bool gap;
    configure(UART_PORT_4);
    configure(UART_PORT_6);
    TEST_ASSERT_TRUE(uart_rx_start(UART_PORT_4));
    TEST_ASSERT_TRUE(uart_rx_start(UART_PORT_6));
    fail_starts = 1;
    rx_error(UART_PORT_4);
    regs[UART_PORT_4].CR = DMA_SxCR_EN;
    ticks = UINT32_MAX - 20u;
    TickType_t begin = ticks;
    TEST_ASSERT_EQUAL_UINT(0, uart_rx_read(UART_PORT_4, &byte, 1, 81));
    TEST_ASSERT_EQUAL_UINT32(81, ticks - begin);
    TEST_ASSERT_EQUAL_UINT(2, starts[UART_PORT_4]);
    regs[UART_PORT_4].CR = 0;
    TEST_ASSERT_EQUAL_UINT(0, uart_rx_read(UART_PORT_6, &byte, 1, 0));
    TEST_ASSERT_EQUAL_UINT(2, starts[UART_PORT_4]); // 左路读取不能恢复右路。
    TEST_ASSERT_EQUAL_UINT(0, uart_rx_read(UART_PORT_4, &byte, 1, 0));
    TEST_ASSERT_EQUAL_UINT(3, starts[UART_PORT_4]);
    TEST_ASSERT_EQUAL_UINT(1, starts[UART_PORT_6]);
    buffers[UART_PORT_4][0] = 0xA5;
    idle(UART_PORT_4, 1);
    TEST_ASSERT_EQUAL_UINT(1, uart_rx_read_with_gap(UART_PORT_4, &byte, 1, 0, &gap));
    TEST_ASSERT_EQUAL_UINT8(0xA5, byte);
}

/** @brief 左侧 DTS 流满后只交付最近断点后的数据；不因溢出重启 DMA。 */
static void test_stream_overflow_boundary(void)
{
    uint8_t buf[256];
    bool gap;
    if (!buffers[UART_PORT_6])
    {
        configure(UART_PORT_6);
        TEST_ASSERT_TRUE(uart_rx_start(UART_PORT_6));
    }
    // 四整圈填满该路 1024 字节队列，下一半圈溢出。
    for (unsigned cycle = 0; cycle < 4; cycle++)
    {
        idle(UART_PORT_6, 128);
        idle(UART_PORT_6, 256);
    }
    idle(UART_PORT_6, 128);
    for (unsigned chunk = 0; chunk < 4; chunk++)
    {
        TEST_ASSERT_EQUAL_UINT(0, uart_rx_read_with_gap(UART_PORT_6, buf, sizeof buf, 0, &gap));
        TEST_ASSERT_EQUAL_INT(chunk == 3, gap);
    }
    buffers[UART_PORT_6][128] = 0x42;
    idle(UART_PORT_6, 129);
    TEST_ASSERT_EQUAL_UINT(1, uart_rx_read_with_gap(UART_PORT_6, buf, sizeof buf, 0, &gap));
    TEST_ASSERT_FALSE(gap);
    TEST_ASSERT_EQUAL_UINT8(0x42, buf[0]);
    uart_rx_stats_t s;
    uart_rx_get_stats(UART_PORT_6, &s);
    TEST_ASSERT_EQUAL_UINT32(128, s.dropped_bytes);
    TEST_ASSERT_EQUAL_UINT32(1, s.gaps);
    TEST_ASSERT_EQUAL_UINT(1, starts[UART_PORT_6]);
}
/** @brief 串行执行接收边界回归，返回失败数。 */
int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_blocked_cli_recovers);
    RUN_TEST(test_gap_during_receive);
    RUN_TEST(test_uninitialized_and_active);
    RUN_TEST(test_hwt_decoder_handles_gap);
    RUN_TEST(test_dts_retries_only_its_port);
    RUN_TEST(test_stream_overflow_boundary);
    return UNITY_END();
}
