/**
 * @file loop_pkt.c
 * @brief 串口回环测试包的实现，格式见 loop_pkt.h，行为规格见 tests/test_loop_pkt.c。
 */
#include "loop_pkt.h"

#include <string.h>

#include "crc16.h"

/** 16 位序号量程的一半：与期望序号的差 ≥ 它就视为旧包（重复或乱序），不计入丢包 */
#define LOOP_SEQ_HALF_RANGE 0x8000u

size_t loop_pkt_encode(uint16_t seq, const uint8_t *payload, size_t len, uint8_t *out, size_t cap)
{
    // 超长或放不下都不编码：返回 0 让调用方发现，而不是截断后发出一个合法但内容不对的包
    size_t total = len + LOOP_PKT_OVERHEAD;
    if (len > LOOP_PKT_MAX_PAYLOAD || cap < total)
    {
        return 0;
    }

    // 逐字节写帧头（布局见 loop_pkt.h）
    out[0] = LOOP_PKT_SOF0;                           // 帧头第 1 字节 5A
    out[1] = LOOP_PKT_SOF1;                           // 帧头第 2 字节 A5
    out[LOOP_PKT_OFF_SEQ] = (uint8_t)(seq & 0xFFu);   // seq 低字节（小端，低字节在前）
    out[LOOP_PKT_OFF_SEQ + 1u] = (uint8_t)(seq >> 8); // seq 高字节
    out[LOOP_PKT_OFF_LEN] = (uint8_t)len;             // 负载长度，已确认 ≤ 200
    for (size_t i = 0; i < len; i++)
    {
        out[LOOP_PKT_HDR_LEN + i] = payload[i];
    }

    // CRC 范围：从 seq 开始（跳过帧头）到 payload 末尾，即 seq 2 + len 1 + payload
    uint16_t crc = crc16_ccitt(CRC16_CCITT_INIT, &out[LOOP_PKT_OFF_SEQ],
                               LOOP_PKT_HDR_LEN - LOOP_PKT_SOF_LEN + len);
    out[LOOP_PKT_HDR_LEN + len] = (uint8_t)(crc & 0xFFu);   // CRC 低字节
    out[LOOP_PKT_HDR_LEN + len + 1u] = (uint8_t)(crc >> 8); // CRC 高字节
    return total;
}

/**
 * @brief 从窗口开头丢掉 k 个字节，其余前移。
 * @param rx 解析器
 * @param k  要丢的字节数，1..rx->n
 */
static void drop_front(loop_rx_t *rx, size_t k)
{
    rx->n -= k;
    memmove(rx->buf, rx->buf + k, rx->n);
}

/**
 * @brief 窗口开头是一整包：校验 CRC，好包就统计并回调。
 * @param rx    解析器，窗口开头已有 total 字节
 * @param len   负载字节数（帧头里的 len）
 * @param cb    好包回调，可以为 NULL
 * @param ctx   原样传给 cb
 * @return CRC 正确返回 true
 */
static bool check_packet(loop_rx_t *rx, size_t len, loop_rx_cb_t cb, void *ctx)
{
    // 收到的 CRC 在 payload 之后，小端：低字节 | 高字节 << 8
    uint16_t got = (uint16_t)(rx->buf[LOOP_PKT_HDR_LEN + len] |
                              ((uint16_t)rx->buf[LOOP_PKT_HDR_LEN + len + 1u] << 8));
    // 本地按发送端同样的范围（seq..payload）重算
    uint16_t calc = crc16_ccitt(CRC16_CCITT_INIT, &rx->buf[LOOP_PKT_OFF_SEQ],
                                LOOP_PKT_HDR_LEN - LOOP_PKT_SOF_LEN + len);
    if (got != calc)
    {
        return false;
    }
    // seq 小端：低字节在前
    uint16_t seq = (uint16_t)(rx->buf[LOOP_PKT_OFF_SEQ] |
                              ((uint16_t)rx->buf[LOOP_PKT_OFF_SEQ + 1u] << 8));
    // 丢包推算：与期望序号的差按 16 位无符号相减，65535 → 0 的回绕自动正确。
    // 差 ≥ 32768 视为重复或乱序的旧包（回环测试里不该出现），不当成丢了几万包
    // 旧包既不计丢包，也不更新期望序号，否则下一个正常包会被误算出一大段「丢包」
    uint16_t gap = (uint16_t)(seq - rx->next_seq);
    if (!rx->have_seq || gap < LOOP_SEQ_HALF_RANGE)
    {
        if (rx->have_seq)
        {
            rx->stats.lost_pkts += gap;
        }
        rx->have_seq = true;
        rx->next_seq = (uint16_t)(seq + 1u);
    }
    rx->stats.good_pkts++;
    rx->stats.good_bytes += (uint32_t)(len + LOOP_PKT_OVERHEAD);
    if (cb != NULL)
    {
        cb(seq, &rx->buf[LOOP_PKT_HDR_LEN], len, ctx);
    }
    return true;
}

/**
 * @brief 反复检查窗口开头，直到它是一个还没收齐的合法包前缀（或窗口为空）。
 * @param rx  解析器
 * @param cb  好包回调，可以为 NULL
 * @param ctx 原样传给 cb
 *
 * 规则：开头不像合法包（帧头不对、len 超限、CRC 错）就只丢 1 个字节再看，坏数据后面的字节仍留在窗口里，
 * 其中的好包不会被连带丢掉；好包则整包移走。窗口长度不会超过一包的最大长度：
 * 一旦收齐 len 指示的整包就立刻判定并移走。
 */
static void scan_window(loop_rx_t *rx, loop_rx_cb_t cb, void *ctx)
{
    while (rx->n > 0)
    {
        // 帧头第 1、2 字节不对（第 2 字节收到了才检查）：窗口开头这个字节是垃圾
        bool sof1_bad = (rx->n >= LOOP_PKT_SOF_LEN) && (rx->buf[1] != LOOP_PKT_SOF1);
        if (rx->buf[0] != LOOP_PKT_SOF0 || sof1_bad)
        {
            rx->stats.skipped_bytes++;
            drop_front(rx, 1);
            continue;
        }
        if (rx->n < LOOP_PKT_HDR_LEN)
        {
            return; // 帧头还没收齐
        }
        size_t len = rx->buf[LOOP_PKT_OFF_LEN];
        if (len > LOOP_PKT_MAX_PAYLOAD)
        {
            // len 超限说明这不是真的帧头（或已损坏）
            rx->stats.skipped_bytes++;
            drop_front(rx, 1);
            continue;
        }
        size_t total = len + LOOP_PKT_OVERHEAD;
        if (rx->n < total)
        {
            return; // 包还没收齐
        }
        if (check_packet(rx, len, cb, ctx))
        {
            drop_front(rx, total);
        }
        else
        {
            rx->stats.crc_errors++;
            rx->stats.skipped_bytes++;
            drop_front(rx, 1);
        }
    }
}

void loop_rx_init(loop_rx_t *rx)
{
    rx->n = 0;
    rx->have_seq = false;
    rx->next_seq = 0;
    rx->stats = (loop_rx_stats_t){0};
}

void loop_rx_feed(loop_rx_t *rx, const uint8_t *data, size_t n, loop_rx_cb_t cb, void *ctx)
{
    // 每进来一个字节就追加到窗口末尾并扫描；扫描保证窗口里最多是「一个还没收齐的包」，
    // 所以追加前 rx->n < LOOP_PKT_MAX_LEN，不会越界
    for (size_t i = 0; i < n; i++)
    {
        rx->buf[rx->n++] = data[i];
        scan_window(rx, cb, ctx);
    }
}
