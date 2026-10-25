/**
 * @file maix_link.c
 * @brief MaixCAM2 链路帧层的实现，格式见 maix_link.h，行为规格见 tests/test_maix_link.c。
 */
#include "maix_link.h"

#include <string.h>

#include "crc16.h"

/** 8 位序号量程的一半：与期望序号之差 ≥ 128 视为旧帧（协议 v0.2 约定 4） */
#define MAIX_SEQ_HALF_RANGE 128u

size_t maix_frame_encode(uint8_t msg_id, uint8_t seq, const uint8_t *payload, size_t len,
                         uint8_t *out, size_t cap)
{
    // 超长或放不下都不编码：返回 0 让调用方发现，不发截断的帧
    size_t total = len + MAIX_OVERHEAD;
    if (len > MAIX_MAX_PAYLOAD || cap < total)
    {
        return 0;
    }

    // 逐字节写帧头（布局见 maix_link.h）
    out[0] = MAIX_SOF0;                             // SOF 第 1 字节 AA
    out[1] = MAIX_SOF1;                             // SOF 第 2 字节 55
    out[MAIX_OFF_VER] = MAIX_VER;                   // 协议版本
    out[MAIX_OFF_ID] = msg_id;                      // 消息类型
    out[MAIX_OFF_SEQ] = seq;                        // 发送序号
    out[MAIX_OFF_LEN] = (uint8_t)(len & 0xFFu);     // len 低字节（小端）
    out[MAIX_OFF_LEN + 1u] = (uint8_t)(len >> 8);   // len 高字节
    for (size_t i = 0; i < len; i++)
    {
        out[MAIX_HDR_LEN + i] = payload[i];
    }

    // CRC 范围：从 ver 到 payload 末尾（协议 §2），即帧头去掉 SOF 的 5 字节 + payload；小端写在最后
    uint16_t crc =
        crc16_ccitt(CRC16_CCITT_INIT, &out[MAIX_OFF_VER], MAIX_HDR_LEN - MAIX_SOF_LEN + len);
    out[MAIX_HDR_LEN + len] = (uint8_t)(crc & 0xFFu);   // CRC 低字节
    out[MAIX_HDR_LEN + len + 1u] = (uint8_t)(crc >> 8); // CRC 高字节
    return total;
}

/**
 * @brief 从窗口开头丢掉 k 个字节，其余前移。
 * @param rx 解析器
 * @param k  要丢的字节数，1..rx->n
 */
static void drop_front(maix_rx_t *rx, size_t k)
{
    rx->n -= k;
    memmove(rx->buf, rx->buf + k, rx->n);
}

/**
 * @brief 窗口开头已收齐一整帧：校验 CRC，好帧就统计并回调。
 * @param rx  解析器，窗口开头已有 len + 9 字节
 * @param len payload 字节数（帧头里的 len）
 * @param cb  好帧回调，可以为 NULL
 * @param ctx 原样传给 cb
 * @return CRC 正确返回 true（不论版本是否相符）；CRC 错返回 false
 */
static bool check_frame(maix_rx_t *rx, size_t len, maix_frame_cb_t cb, void *ctx)
{
    // 收到的 CRC 在 payload 之后，小端：低字节 | 高字节 << 8
    uint16_t got = (uint16_t)(rx->buf[MAIX_HDR_LEN + len] |
                              ((uint16_t)rx->buf[MAIX_HDR_LEN + len + 1u] << 8));
    // 本地按发送端同样的范围（ver..payload）重算
    uint16_t calc =
        crc16_ccitt(CRC16_CCITT_INIT, &rx->buf[MAIX_OFF_VER], MAIX_HDR_LEN - MAIX_SOF_LEN + len);
    if (got != calc)
    {
        return false;
    }
    // CRC 正确说明这确实是一帧；版本不符就整帧丢弃并计数（v0.2 约定 3），不交给上层
    if (rx->buf[MAIX_OFF_VER] != MAIX_VER)
    {
        rx->stats.ver_errors++;
        return true;
    }
    // 丢帧推算（v0.2 约定 4）：与期望序号之差按 8 位无符号计算，255 → 0 回绕自动正确；
    // 差 ≥ 128 视为乱序或重复的旧帧，不计入丢帧
    // 旧帧既不计丢帧，也不更新期望序号，否则下一个正常帧会被误算出一大段「丢帧」
    uint8_t seq = rx->buf[MAIX_OFF_SEQ];
    uint8_t gap = (uint8_t)(seq - rx->next_seq);
    if (!rx->have_seq || gap < MAIX_SEQ_HALF_RANGE)
    {
        if (rx->have_seq)
        {
            rx->stats.lost_frames += gap;
        }
        rx->have_seq = true;
        rx->next_seq = (uint8_t)(seq + 1u);
    }
    rx->stats.good_frames++;
    if (cb != NULL)
    {
        cb(rx->buf[MAIX_OFF_ID], rx->buf[MAIX_OFF_SEQ], &rx->buf[MAIX_HDR_LEN], len, ctx);
    }
    return true;
}

/**
 * @brief 反复检查窗口开头，直到它是一个还没收齐的合法帧前缀（或窗口为空）。
 * @param rx  解析器
 * @param cb  好帧回调，可以为 NULL
 * @param ctx 原样传给 cb
 *
 * 规则：开头不像合法帧（SOF 不对、len 超限、CRC 错）只丢 1 个字节再看；好帧整帧移走。
 * 一旦收齐 len 指示的整帧就立即判定，所以窗口不会超过 MAIX_MAX_FRAME。
 */
static void scan_window(maix_rx_t *rx, maix_frame_cb_t cb, void *ctx)
{
    while (rx->n > 0)
    {
        // SOF 两字节（第 2 字节收到了才检查）：不对就是垃圾
        bool sof1_bad = (rx->n >= MAIX_SOF_LEN) && (rx->buf[1] != MAIX_SOF1);
        if (rx->buf[0] != MAIX_SOF0 || sof1_bad)
        {
            rx->stats.skipped_bytes++;
            drop_front(rx, 1);
            continue;
        }
        if (rx->n < MAIX_HDR_LEN)
        {
            return; // 帧头还没收齐
        }
        // len 小端两字节
        size_t len = (size_t)rx->buf[MAIX_OFF_LEN] | ((size_t)rx->buf[MAIX_OFF_LEN + 1u] << 8);
        if (len > MAIX_MAX_PAYLOAD)
        {
            // len 超限（v0.2 约定 2）：不可能是真的帧头，丢 1 字节重新找
            rx->stats.skipped_bytes++;
            drop_front(rx, 1);
            continue;
        }
        size_t total = len + MAIX_OVERHEAD;
        if (rx->n < total)
        {
            return; // 帧还没收齐
        }
        if (check_frame(rx, len, cb, ctx))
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

void maix_rx_init(maix_rx_t *rx)
{
    rx->n = 0;
    rx->have_seq = false;
    rx->next_seq = 0;
    rx->stats = (maix_rx_stats_t){0};
}

void maix_rx_feed(maix_rx_t *rx, const uint8_t *data, size_t n, maix_frame_cb_t cb, void *ctx)
{
    // 每进来一个字节就追加并扫描；扫描保证窗口里最多是「一个还没收齐的帧」，追加前 n < MAIX_MAX_FRAME
    for (size_t i = 0; i < n; i++)
    {
        rx->buf[rx->n++] = data[i];
        scan_window(rx, cb, ctx);
    }
}
