/**
 * @file test_maix_link.c
 * @brief MaixCAM2 链路帧层的电脑端单元测试：编码（第 4 项 seam A）与解析器（seam B），2026-10-26 与用户确认。
 *
 * 期望值的独立来源：protocol/vectors/maix_frames.txt（gen_maix_vectors.py 按协议表逐字段 struct 拼接、
 * CRC 由 CPython binascii 计算，不依赖本实现；与 Python 端共用），以及按协议格式手写的字节。
 */
#include "unity.h"
#include "vec_util.h"
#include "maix_link.h"
#include "crc16.h"

#include <stdio.h>
#include <string.h>

/** 解析器测试用：记录每次好帧回调 */
typedef struct
{
    int calls;                         /**< 回调次数 */
    uint8_t id[8];                     /**< 每次回调的 msg_id（最多记 8 次） */
    uint8_t seq[8];                    /**< 每次回调的 seq */
    size_t len[8];                     /**< 每次回调的 payload 长度 */
    uint8_t payload[8][MAIX_MAX_PAYLOAD]; /**< 每次回调的 payload 拷贝 */
} spy_t;

static spy_t spy;
static maix_rx_t rx;

/**
 * @brief 好帧回调的记录器。
 * @param id      msg_id
 * @param seq     发送序号
 * @param payload 消息内容
 * @param len     payload 长度
 * @param ctx     未用
 */
static void on_frame(uint8_t id, uint8_t seq, const uint8_t *payload, size_t len, void *ctx)
{
    (void)ctx;
    if (spy.calls < 8)
    {
        spy.id[spy.calls] = id;
        spy.seq[spy.calls] = seq;
        spy.len[spy.calls] = len;
        memcpy(spy.payload[spy.calls], payload, len);
    }
    spy.calls++;
}

/**
 * @brief 测试辅助：编码一帧到 out（编码器已由金标准向量单独验证）。
 * @param id      msg_id
 * @param seq     发送序号
 * @param payload 负载字符串（ASCII）
 * @param out     输出缓冲区，至少 MAIX_MAX_FRAME
 * @return 帧字节数
 */
static size_t make_frame(uint8_t id, uint8_t seq, const char *payload, uint8_t *out)
{
    return maix_frame_encode(id, seq, (const uint8_t *)payload, strlen(payload), out,
                             MAIX_MAX_FRAME);
}

/** @brief Unity 在每个测试前调用：清空记录器、初始化解析器。 */
void setUp(void)
{
    memset(&spy, 0, sizeof spy);
    maix_rx_init(&rx);
}

/** @brief Unity 在每个测试后调用。 */
void tearDown(void)
{
}

/** @brief 编码：金标准向量文件里的每一行都要逐字节一致（含 seq 255、空 payload）。 */
static void test_encode_golden_vectors(void)
{
    FILE *f = fopen(VECTORS_DIR "/maix_frames.txt", "r");
    TEST_ASSERT_NOT_NULL_MESSAGE(f, "cannot open maix_frames vector file");
    char line[1200];
    int checked = 0;
    while (fgets(line, sizeof line, f) != NULL)
    {
        if (line[0] == '#' || line[0] == '\n')
        {
            continue;
        }
        unsigned id;
        unsigned seq;
        char payload_hex[520];
        char expect_hex[540];
        int fields = sscanf(line, "%x %u %519s %539s", &id, &seq, payload_hex, expect_hex);
        TEST_ASSERT_EQUAL_INT(4, fields);
        uint8_t payload[MAIX_MAX_PAYLOAD];
        uint8_t expect[MAIX_MAX_FRAME];
        size_t plen = vec_hex_to_bytes(payload_hex, payload, sizeof payload);
        size_t elen = vec_hex_to_bytes(expect_hex, expect, sizeof expect);

        uint8_t out[MAIX_MAX_FRAME];
        size_t n = maix_frame_encode((uint8_t)id, (uint8_t)seq, payload, plen, out, sizeof out);
        TEST_ASSERT_EQUAL_size_t_MESSAGE(elen, n, expect_hex);
        TEST_ASSERT_EQUAL_HEX8_ARRAY_MESSAGE(expect, out, elen, expect_hex);
        checked++;
    }
    fclose(f);
    TEST_ASSERT_TRUE(checked >= 4);
}

/** @brief 一个好帧：回调一次，msg_id、seq、payload 原样交出，good_frames = 1。 */
static void test_parse_single_good_frame(void)
{
    uint8_t f[MAIX_MAX_FRAME];
    size_t n = make_frame(0x81, 9, "STATUS", f);

    maix_rx_feed(&rx, f, n, on_frame, NULL);

    TEST_ASSERT_EQUAL_INT(1, spy.calls);
    TEST_ASSERT_EQUAL_HEX8(0x81, spy.id[0]);
    TEST_ASSERT_EQUAL_UINT8(9, spy.seq[0]);
    TEST_ASSERT_EQUAL_size_t(6, spy.len[0]);
    TEST_ASSERT_EQUAL_MEMORY("STATUS", spy.payload[0], 6);
    TEST_ASSERT_EQUAL_UINT32(1, rx.stats.good_frames);
}

/** @brief 半帧：拆成 3、5、剩余三段喂入，收齐前不回调，收齐后结果与整帧相同。 */
static void test_parse_split_frame(void)
{
    uint8_t f[MAIX_MAX_FRAME];
    size_t n = make_frame(0x83, 1, "targets", f);

    maix_rx_feed(&rx, f, 3, on_frame, NULL);
    maix_rx_feed(&rx, f + 3, 5, on_frame, NULL);
    TEST_ASSERT_EQUAL_INT(0, spy.calls);
    maix_rx_feed(&rx, f + 8, n - 8, on_frame, NULL);

    TEST_ASSERT_EQUAL_INT(1, spy.calls);
    TEST_ASSERT_EQUAL_MEMORY("targets", spy.payload[0], 7);
}

/** @brief 粘包：两帧一次喂入，依次回调（第二帧 payload 为空也要能交出）。 */
static void test_parse_two_frames_in_one_feed(void)
{
    uint8_t buf[2 * MAIX_MAX_FRAME];
    size_t n = make_frame(0x81, 1, "ab", buf);
    n += make_frame(0x04, 2, "", buf + n);

    maix_rx_feed(&rx, buf, n, on_frame, NULL);

    TEST_ASSERT_EQUAL_INT(2, spy.calls);
    TEST_ASSERT_EQUAL_HEX8(0x04, spy.id[1]);
    TEST_ASSERT_EQUAL_size_t(0, spy.len[1]);
}

/** @brief 开头垃圾：3 个随意字节 + 孤立的 AA（后面不是 55）再接好帧 → 好帧照常解析，丢弃 4 字节。 */
static void test_parse_resyncs_after_garbage(void)
{
    uint8_t buf[4 + MAIX_MAX_FRAME] = {0x01, 0x55, 0x37, 0xAA};
    size_t n = 4 + make_frame(0x82, 3, "resp", buf + 4);

    maix_rx_feed(&rx, buf, n, on_frame, NULL);

    TEST_ASSERT_EQUAL_INT(1, spy.calls);
    TEST_ASSERT_EQUAL_HEX8(0x82, spy.id[0]);
    TEST_ASSERT_EQUAL_UINT32(4, rx.stats.skipped_bytes);
}

/** @brief CRC 错：改坏第一帧 payload 的一个字节 → 不回调、crc_errors = 1；后面的好帧照样交出。 */
static void test_parse_crc_error_then_recovers(void)
{
    uint8_t buf[2 * MAIX_MAX_FRAME];
    size_t n1 = make_frame(0x81, 1, "abc", buf);
    buf[MAIX_HDR_LEN + 1u] ^= 0x10u; // 改坏 payload 第 2 个字节
    size_t n = n1 + make_frame(0x81, 2, "def", buf + n1);

    maix_rx_feed(&rx, buf, n, on_frame, NULL);

    TEST_ASSERT_EQUAL_INT(1, spy.calls);
    TEST_ASSERT_EQUAL_UINT8(2, spy.seq[0]);
    TEST_ASSERT_EQUAL_UINT32(1, rx.stats.crc_errors);
}

/** @brief len = 248（超过 247）的假帧头：立即重新同步，不会傻等 257 字节而吞掉后面的好帧。 */
static void test_parse_oversize_len_resyncs(void)
{
    uint8_t buf[7 + MAIX_MAX_FRAME] = {0xAA, 0x55, 0x01, 0x83, 0x00, 248, 0x00};
    size_t n = 7 + make_frame(0x84, 5, "opp", buf + 7);

    maix_rx_feed(&rx, buf, n, on_frame, NULL);

    TEST_ASSERT_EQUAL_INT(1, spy.calls);
    TEST_ASSERT_EQUAL_HEX8(0x84, spy.id[0]);
    TEST_ASSERT_EQUAL_UINT32(0, rx.stats.crc_errors);
    TEST_ASSERT_EQUAL_UINT32(7, rx.stats.skipped_bytes);
}

/**
 * @brief 版本不符（v0.2 约定 3）：ver = 0x02 但 CRC 正确的一帧 → 不回调、ver_errors = 1、不计 CRC 错，
 *        整帧丢弃（不当作垃圾逐字节跳过，skipped_bytes 仍为 0），后面的好帧照常交出。
 *        这一帧手工拼：协议格式 AA 55 | 02 | 81 | 00 | 01 00 | 7A | crc，CRC 用 crc16 模块按协议范围计算。
 */
static void test_parse_version_mismatch_dropped(void)
{
    uint8_t buf[10 + MAIX_MAX_FRAME] = {0xAA, 0x55, 0x02, 0x81, 0x00, 0x01, 0x00, 0x7A};
    uint16_t crc = crc16_ccitt(CRC16_CCITT_INIT, &buf[2], 6); // 范围 ver..payload：6 字节
    buf[8] = (uint8_t)(crc & 0xFFu);
    buf[9] = (uint8_t)(crc >> 8);
    size_t n = 10 + make_frame(0x81, 1, "ok", buf + 10);

    maix_rx_feed(&rx, buf, n, on_frame, NULL);

    TEST_ASSERT_EQUAL_INT(1, spy.calls);
    TEST_ASSERT_EQUAL_UINT8(1, spy.seq[0]);
    TEST_ASSERT_EQUAL_UINT32(1, rx.stats.ver_errors);
    TEST_ASSERT_EQUAL_UINT32(0, rx.stats.crc_errors);
    TEST_ASSERT_EQUAL_UINT32(0, rx.stats.skipped_bytes);
}

/**
 * @brief 测试辅助：按顺序喂入一串 seq 的好帧（msg_id 0x81，payload "s"）。
 * @param seqs 序号数组
 * @param k    个数
 */
static void feed_seqs(const uint8_t *seqs, size_t k)
{
    uint8_t f[MAIX_MAX_FRAME];
    for (size_t i = 0; i < k; i++)
    {
        size_t n = make_frame(0x81, seqs[i], "s", f);
        maix_rx_feed(&rx, f, n, on_frame, NULL);
    }
}

/** @brief 丢帧统计（v0.2 约定 4）：seq 10、11、14 → 缺 12、13，lost_frames = 2。 */
static void test_seq_gap_counts_lost(void)
{
    const uint8_t seqs[] = {10, 11, 14};
    feed_seqs(seqs, 3);
    TEST_ASSERT_EQUAL_UINT32(2, rx.stats.lost_frames);
}

/** @brief seq 是 u8：254、255、1 → 只缺 0，lost_frames = 1。 */
static void test_seq_wraparound(void)
{
    const uint8_t seqs[] = {254, 255, 1};
    feed_seqs(seqs, 3);
    TEST_ASSERT_EQUAL_UINT32(1, rx.stats.lost_frames);
}

/** @brief 乱序的旧帧（差 ≥ 128）不算丢帧：50、51 之后来了 40 → lost_frames 仍为 0。 */
static void test_seq_old_frame_not_counted(void)
{
    const uint8_t seqs[] = {50, 51, 40};
    feed_seqs(seqs, 3);
    TEST_ASSERT_EQUAL_UINT32(0, rx.stats.lost_frames);
}

/**
 * @brief 旧帧之后再来正常帧：50、51、40、52 → 40 是旧帧，既不计丢帧、也不能把期望序号拉回 41；
 *        52 紧跟在 51 之后，所以丢帧仍为 0（若期望序号被拉回 41，会误算出 11）。
 */
static void test_seq_old_frame_does_not_reset_expectation(void)
{
    const uint8_t seqs[] = {50, 51, 40, 52};
    feed_seqs(seqs, 4);
    TEST_ASSERT_EQUAL_UINT32(0, rx.stats.lost_frames);
}

/**
 * @brief 测试入口：依次运行本文件的全部测试。
 * @return 失败的测试个数，0 表示全部通过（ctest 据此判定）
 */
int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_encode_golden_vectors);
    RUN_TEST(test_parse_single_good_frame);
    RUN_TEST(test_parse_split_frame);
    RUN_TEST(test_parse_two_frames_in_one_feed);
    RUN_TEST(test_parse_resyncs_after_garbage);
    RUN_TEST(test_parse_crc_error_then_recovers);
    RUN_TEST(test_parse_oversize_len_resyncs);
    RUN_TEST(test_parse_version_mismatch_dropped);
    RUN_TEST(test_seq_gap_counts_lost);
    RUN_TEST(test_seq_wraparound);
    RUN_TEST(test_seq_old_frame_not_counted);
    RUN_TEST(test_seq_old_frame_does_not_reset_expectation);
    return UNITY_END();
}
