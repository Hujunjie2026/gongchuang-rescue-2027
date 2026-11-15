/**
 * @file uart_loop.c
 * @brief 串口收发压力测试的实现，接口说明见 uart_loop.h。
 *
 * 单任务交替进行：发一包（阻塞到发完，921600 下 207 字节约 2.2 ms）→ 把这期间收到的字节全部取出喂给解析器
 * → 发下一包。USART2 的流缓冲区 4096 字节，能缓住对方约 44 ms 的满速数据，远大于一包的发送时间。
 * 全部发完后继续收，直到 1 s 没有新字节（对方也发完了）为止。
 */
#include "uart_loop.h"

#include "cmsis_os.h"
#include "log.h"
#include "safety_task.h"
#include "time_us.h"
#include "uart_tx.h"

/** 单包发送超时（ms）：207 字节在 115200 下约 18 ms，留足余量；超时说明发送卡住了，记一次失败 */
#define UART_LOOP_TX_TIMEOUT_MS 100u
/** 判定「对方也发完了」的接收空闲时间（ms） */
#define UART_LOOP_IDLE_MS 1000u
/** 每次从流缓冲区取多少字节 */
#define UART_LOOP_RX_CHUNK 256u
/** USART3 流缓冲容量为 1024 字节（uart_rx.c）；单次最多清一整队列，不能因外部传感器持续发送而不返回。 */
#define UART3_DRAIN_LIMIT 1024u
/** 1 ms = 1000 µs */
#define US_PER_MS 1000u
/** 伪随机数初值（任取非 0 值）；负载内容只需「不是固定图案」，CRC 已能发现任何改动 */
#define UART_LOOP_PRNG_SEED 0x2545F491u

/* 这些缓冲区只有命令行任务用，放静态区，不占 4 KB 的任务栈 */
static loop_rx_t loop_rx;
static uint8_t tx_pkt[LOOP_PKT_MAX_LEN];
static uint8_t payload[LOOP_PKT_MAX_PAYLOAD];
static uint8_t rx_chunk[UART_LOOP_RX_CHUNK];

/**
 * @brief xorshift32 伪随机数（Marsaglia 2003），周期 2^32 − 1。
 * @param state 状态，非 0；原地更新
 * @return 新的 32 位随机数
 */
static uint32_t xorshift32(uint32_t *state)
{
    uint32_t x = *state;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    *state = x;
    return x;
}

/**
 * @brief 把流缓冲区里现有的字节全部取出喂给解析器。
 * @param port       串口
 * @param timeout_ms 第一次读的等待时间（ms），之后的读不等待
 * @return 本次取到的总字节数
 */
static uint32_t drain(uart_port_t port, uint32_t timeout_ms)
{
    uint32_t total = 0;
    size_t n = uart_rx_read(port, rx_chunk, sizeof rx_chunk, timeout_ms);
    while (n > 0)
    {
        loop_rx_feed(&loop_rx, rx_chunk, n, NULL, NULL);
        total += (uint32_t)n;
        if (port == UART_PORT_3 && total >= UART3_DRAIN_LIMIT)
        {
            break;
        }
        n = uart_rx_read(port, rx_chunk, sizeof rx_chunk, 0);
    }
    return total;
}

/**
 * @brief 两次统计相减（各字段都是只增的 32 位计数，无符号相减跨回绕也对）。
 * @param a   开始时
 * @param b   结束时
 * @param out b − a
 */
static void stats_delta(const uart_rx_stats_t *a, const uart_rx_stats_t *b, uart_rx_stats_t *out)
{
    out->rx_bytes = b->rx_bytes - a->rx_bytes;
    out->dropped_bytes = b->dropped_bytes - a->dropped_bytes;
    out->restarts = b->restarts - a->restarts;
    out->err_ore = b->err_ore - a->err_ore;
    out->err_fe = b->err_fe - a->err_fe;
    out->err_ne = b->err_ne - a->err_ne;
    out->err_pe = b->err_pe - a->err_pe;
}

bool uart_loop_run(uart_port_t port, uint32_t payload_len, uint32_t rounds, uart_loop_report_t *rep)
{
    *rep = (uart_loop_report_t){0};
    if ((port != UART_PORT_2 && port != UART_PORT_3) || payload_len == 0 ||
        payload_len > LOOP_PKT_MAX_PAYLOAD || rounds == 0 || rounds > UART_LOOP_MAX_ROUNDS ||
        !uart_rx_start(port))
    {
        return false;
    }

    // 第 1 步：清掉开始前积存的旧数据，统计从干净的状态开始
    size_t discarded = 0u;
    size_t nread;
    while ((port != UART_PORT_3 || discarded < UART3_DRAIN_LIMIT) &&
           (nread = uart_rx_read(port, rx_chunk, sizeof rx_chunk, 0)) > 0u)
    {
        discarded += nread;
    }
    loop_rx_init(&loop_rx);
    uart_rx_stats_t s0;
    uart_rx_get_stats(port, &s0);

    // 第 2 步：通知电脑端开始发送（同步点），然后边发边收
    log_printf("uart loop start\r\n");
    uint32_t t0_us = time_us();
    uint32_t prng = UART_LOOP_PRNG_SEED;
    for (uint32_t i = 0; i < rounds; i++)
    {
        // 台架测试不能延续到比赛中：进入比赛模式就停止发送，也不再读串口（USART2 要还给 vision_link）
        if (safety_mode() == MODE_MATCH)
        {
            rep->aborted = true;
            break;
        }
        for (uint32_t k = 0; k < payload_len; k++)
        {
            payload[k] = (uint8_t)xorshift32(&prng);
        }
        size_t n = loop_pkt_encode((uint16_t)i, payload, payload_len, tx_pkt, sizeof tx_pkt);
        if (uart_tx_send(port, tx_pkt, n, UART_LOOP_TX_TIMEOUT_MS))
        {
            rep->tx_pkts++;
            rep->tx_bytes += (uint32_t)n;
        }
        else
        {
            rep->tx_fail++;
        }
        (void)drain(port, 0);
    }

    // 第 3 步：发完后继续收，直到连续 1 s 没有新字节（中止时跳过，见上）
    // USART3 自环时两端同步，发完后一个空闲窗口已足够；即使误接了持续输出的传感器也必须交还接收权。
    uint32_t tail_ms = osKernelGetTickCount();
    while (!rep->aborted && (port != UART_PORT_3 || osKernelGetTickCount() - tail_ms < UART_LOOP_IDLE_MS) &&
           drain(port, UART_LOOP_IDLE_MS) > 0)
    {
        rep->aborted = safety_mode() == MODE_MATCH;
    }
    // 空闲等待本身不算传输时间。osDelay 类等待可能比 1000 ms 短不到 1 个节拍，
    // 包很少时总用时可能小于等待时间，先判断再减，避免无符号下溢成 42 亿
    uint32_t total_ms = (time_us() - t0_us) / US_PER_MS;
    rep->elapsed_ms = (total_ms > UART_LOOP_IDLE_MS) ? total_ms - UART_LOOP_IDLE_MS : 0u;

    uart_rx_stats_t s1;
    uart_rx_get_stats(port, &s1);
    stats_delta(&s0, &s1, &rep->uart_delta);
    rep->rx = loop_rx.stats;
    return true;
}
