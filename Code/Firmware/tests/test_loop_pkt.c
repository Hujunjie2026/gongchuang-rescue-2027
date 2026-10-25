/**
 * @file test_loop_pkt.c
 * @brief 串口回环测试包的电脑端单元测试：编码（seam B）与解析器（seam C），2026-10-25 与用户确认。
 *
 * 期望值的独立来源：protocol/vectors/loop_pkt.txt（按 loop_pkt.h 的格式手工拼接、CRC 由 CPython binascii
 * 计算，与 Python 端共用），以及按格式手写的字节序列。
 */
#include "unity.h"
#include "vec_util.h"
#include "loop_pkt.h"

#include <stdio.h>
#include <string.h>

/** 解析器测试用：记录每次好包回调 */
typedef struct
{
    int calls;                                /**< 回调次数 */
    uint16_t seq[8];                          /**< 每次回调的 seq（最多记 8 次） */
    size_t len[8];                            /**< 每次回调的负载长度 */
    uint8_t payload[8][LOOP_PKT_MAX_PAYLOAD]; /**< 每次回调的负载拷贝 */
} spy_t;

static spy_t spy;
static loop_rx_t rx;

/**
 * @brief 好包回调的记录器。
 * @param seq     包序号
 * @param payload 负载
 * @param len     负载长度
 * @param ctx     未用
 */
static void on_pkt(uint16_t seq, const uint8_t *payload, size_t len, void *ctx)
{
    (void)ctx;
    if (spy.calls < 8)
    {
        spy.seq[spy.calls] = seq;
        spy.len[spy.calls] = len;
        memcpy(spy.payload[spy.calls], payload, len);
    }
    spy.calls++;
}

/**
 * @brief 测试辅助：编码一包到 out，返回字节数（编码器已由金标准向量单独验证）。
 * @param seq     包序号
 * @param payload 负载字符串（ASCII）
 * @param out     输出缓冲区，至少 LOOP_PKT_MAX_LEN
 * @return 包字节数
 */
static size_t make_pkt(uint16_t seq, const char *payload, uint8_t *out)
{
    return loop_pkt_encode(seq, (const uint8_t *)payload, strlen(payload), out, LOOP_PKT_MAX_LEN);
}

/** @brief Unity 在每个测试前调用：清空记录器、初始化解析器。 */
void setUp(void)
{
    memset(&spy, 0, sizeof spy);
    loop_rx_init(&rx);
}

/** @brief Unity 在每个测试后调用。 */
void tearDown(void)
{
}

/** @brief 编码：金标准向量文件里的每一行都要逐字节一致。 */
static void test_encode_golden_vectors(void)
{
    FILE *f = fopen(VECTORS_DIR "/loop_pkt.txt", "r");
    TEST_ASSERT_NOT_NULL_MESSAGE(f, "cannot open loop_pkt vector file");
    char line[1024];
    int checked = 0;
    while (fgets(line, sizeof line, f) != NULL)
    {
        if (line[0] == '#' || line[0] == '\n')
        {
            continue;
        }
        unsigned seq;
        char payload_hex[512];
        char expect_hex[512];
        TEST_ASSERT_EQUAL_INT(3, sscanf(line, "%x %511s %511s", &seq, payload_hex, expect_hex));
        uint8_t payload[LOOP_PKT_MAX_PAYLOAD];
        uint8_t expect[LOOP_PKT_MAX_LEN];
        size_t plen = vec_hex_to_bytes(payload_hex, payload, sizeof payload);
        size_t elen = vec_hex_to_bytes(expect_hex, expect, sizeof expect);

        uint8_t out[LOOP_PKT_MAX_LEN];
        size_t n = loop_pkt_encode((uint16_t)seq, payload, plen, out, sizeof out);
        TEST_ASSERT_EQUAL_size_t_MESSAGE(elen, n, expect_hex);
        TEST_ASSERT_EQUAL_HEX8_ARRAY_MESSAGE(expect, out, elen, expect_hex);
        checked++;
    }
    fclose(f);
    TEST_ASSERT_TRUE(checked >= 4);
}

/** @brief 编码：payload 超过 200 字节、或输出缓冲区放不下整包时返回 0，不做截断。 */
static void test_encode_rejects_oversize_and_small_buffer(void)
{
    uint8_t payload[LOOP_PKT_MAX_PAYLOAD + 1] = {0};
    uint8_t out[LOOP_PKT_MAX_LEN + 1];

    TEST_ASSERT_EQUAL_size_t(
        0, loop_pkt_encode(1, payload, LOOP_PKT_MAX_PAYLOAD + 1, out, sizeof out));
    // 2 字节 payload 的包是 9 字节，给 8 字节的缓冲区要拒绝；给 9 字节正好可以
    TEST_ASSERT_EQUAL_size_t(0, loop_pkt_encode(1, payload, 2, out, 8));
    TEST_ASSERT_EQUAL_size_t(9, loop_pkt_encode(1, payload, 2, out, 9));
    // 上限本身可以
    TEST_ASSERT_EQUAL_size_t(LOOP_PKT_MAX_LEN,
                             loop_pkt_encode(1, payload, LOOP_PKT_MAX_PAYLOAD, out, sizeof out));
}

/** @brief 解析：一个完整的好包 → 回调一次，seq 和负载原样交出，统计 1 个好包、9 字节。 */
static void test_parse_single_good_packet(void)
{
    uint8_t p[LOOP_PKT_MAX_LEN];
    size_t n = make_pkt(0x0102, "AB", p);

    loop_rx_feed(&rx, p, n, on_pkt, NULL);

    TEST_ASSERT_EQUAL_INT(1, spy.calls);
    TEST_ASSERT_EQUAL_HEX16(0x0102, spy.seq[0]);
    TEST_ASSERT_EQUAL_size_t(2, spy.len[0]);
    TEST_ASSERT_EQUAL_MEMORY("AB", spy.payload[0], 2);
    TEST_ASSERT_EQUAL_UINT32(1, rx.stats.good_pkts);
    TEST_ASSERT_EQUAL_UINT32(9, rx.stats.good_bytes);
}

/** @brief 半包：一包拆成 1 字节、4 字节、剩余三次喂入，结果与一次喂入相同。 */
static void test_parse_split_packet(void)
{
    uint8_t p[LOOP_PKT_MAX_LEN];
    size_t n = make_pkt(5, "hello", p);

    loop_rx_feed(&rx, p, 1, on_pkt, NULL);
    loop_rx_feed(&rx, p + 1, 4, on_pkt, NULL);
    TEST_ASSERT_EQUAL_INT(0, spy.calls); // 没收齐前不能回调
    loop_rx_feed(&rx, p + 5, n - 5, on_pkt, NULL);

    TEST_ASSERT_EQUAL_INT(1, spy.calls);
    TEST_ASSERT_EQUAL_HEX16(5, spy.seq[0]);
    TEST_ASSERT_EQUAL_MEMORY("hello", spy.payload[0], 5);
}

/** @brief 粘包：两包首尾相连一次喂入 → 依次回调两次。 */
static void test_parse_two_packets_in_one_feed(void)
{
    uint8_t buf[2 * LOOP_PKT_MAX_LEN];
    size_t n = make_pkt(1, "x", buf);
    n += make_pkt(2, "yz", buf + n);

    loop_rx_feed(&rx, buf, n, on_pkt, NULL);

    TEST_ASSERT_EQUAL_INT(2, spy.calls);
    TEST_ASSERT_EQUAL_HEX16(1, spy.seq[0]);
    TEST_ASSERT_EQUAL_HEX16(2, spy.seq[1]);
    TEST_ASSERT_EQUAL_size_t(2, spy.len[1]);
}

/**
 * @brief 开头有垃圾：3 个随意字节 + 一个孤立的 5A（后面不是 A5）+ 好包 →
 *        好包照常解析，被丢弃的 4 个字节计入 skipped_bytes。
 */
static void test_parse_skips_garbage_before_packet(void)
{
    uint8_t buf[4 + LOOP_PKT_MAX_LEN] = {0x11, 0x22, 0x33, 0x5A};
    size_t n = 4 + make_pkt(9, "ok", buf + 4);

    loop_rx_feed(&rx, buf, n, on_pkt, NULL);

    TEST_ASSERT_EQUAL_INT(1, spy.calls);
    TEST_ASSERT_EQUAL_HEX16(9, spy.seq[0]);
    TEST_ASSERT_EQUAL_UINT32(4, rx.stats.skipped_bytes);
}

/**
 * @brief CRC 错：第一包改坏一个负载字节 → 不回调、crc_errors = 1；
 *        紧跟其后的好包照样被解析出来（坏包的字节都计入 skipped_bytes）。
 */
static void test_parse_crc_error_then_recovers(void)
{
    uint8_t buf[2 * LOOP_PKT_MAX_LEN];
    size_t n1 = make_pkt(1, "abc", buf);
    buf[6] ^= 0x01u; // 改坏负载第 2 个字节（下标 5 是负载开头）
    size_t n = n1 + make_pkt(2, "def", buf + n1);

    loop_rx_feed(&rx, buf, n, on_pkt, NULL);

    TEST_ASSERT_EQUAL_INT(1, spy.calls);
    TEST_ASSERT_EQUAL_HEX16(2, spy.seq[0]);
    TEST_ASSERT_EQUAL_UINT32(1, rx.stats.crc_errors);
    TEST_ASSERT_EQUAL_UINT32(n1, rx.stats.skipped_bytes);
}

/**
 * @brief len 超过 200：这不可能是合法包，丢掉后马上重新找帧头，不会傻等 255 字节而把后面的好包吞掉。
 */
static void test_parse_oversize_len_resyncs(void)
{
    uint8_t buf[5 + LOOP_PKT_MAX_LEN] = {0x5A, 0xA5, 0x00, 0x00, 201};
    size_t n = 5 + make_pkt(3, "g", buf + 5);

    loop_rx_feed(&rx, buf, n, on_pkt, NULL);

    TEST_ASSERT_EQUAL_INT(1, spy.calls);
    TEST_ASSERT_EQUAL_HEX16(3, spy.seq[0]);
    TEST_ASSERT_EQUAL_UINT32(0, rx.stats.crc_errors);
    TEST_ASSERT_EQUAL_UINT32(5, rx.stats.skipped_bytes);
}

/**
 * @brief 测试辅助：按顺序喂入一串 seq 的好包（负载都是 "s"）。
 * @param seqs 序号数组
 * @param k    个数
 */
static void feed_seqs(const uint16_t *seqs, size_t k)
{
    uint8_t p[LOOP_PKT_MAX_LEN];
    for (size_t i = 0; i < k; i++)
    {
        size_t n = make_pkt(seqs[i], "s", p);
        loop_rx_feed(&rx, p, n, on_pkt, NULL);
    }
}

/** @brief 丢包统计：seq 1、2、5 → 中间缺 3、4，lost_pkts = 2；第一包之前的号不算丢。 */
static void test_seq_gap_counts_lost(void)
{
    const uint16_t seqs[] = {1, 2, 5};
    feed_seqs(seqs, 3);
    TEST_ASSERT_EQUAL_UINT32(3, rx.stats.good_pkts);
    TEST_ASSERT_EQUAL_UINT32(2, rx.stats.lost_pkts);
}

/** @brief seq 回绕：65534、65535、1 → 只缺 0，lost_pkts = 1（不能算成丢了六万多包）。 */
static void test_seq_wraparound(void)
{
    const uint16_t seqs[] = {65534, 65535, 1};
    feed_seqs(seqs, 3);
    TEST_ASSERT_EQUAL_UINT32(1, rx.stats.lost_pkts);
}

/**
 * @brief 旧包之后再来正常包：100、101、50、102 → 50 是旧包（差 ≥ 32768），不计丢包、也不把期望序号拉回 51；
 *        102 紧跟 101，丢包为 0。
 */
static void test_seq_old_packet_does_not_reset_expectation(void)
{
    const uint16_t seqs[] = {100, 101, 50, 102};
    feed_seqs(seqs, 4);
    TEST_ASSERT_EQUAL_UINT32(0, rx.stats.lost_pkts);
}

/**
 * @brief 测试入口：依次运行本文件的全部测试。
 * @return 失败的测试个数，0 表示全部通过（ctest 据此判定）
 */
int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_encode_golden_vectors);
    RUN_TEST(test_encode_rejects_oversize_and_small_buffer);
    RUN_TEST(test_parse_single_good_packet);
    RUN_TEST(test_parse_split_packet);
    RUN_TEST(test_parse_two_packets_in_one_feed);
    RUN_TEST(test_parse_skips_garbage_before_packet);
    RUN_TEST(test_parse_crc_error_then_recovers);
    RUN_TEST(test_parse_oversize_len_resyncs);
    RUN_TEST(test_seq_gap_counts_lost);
    RUN_TEST(test_seq_wraparound);
    RUN_TEST(test_seq_old_packet_does_not_reset_expectation);
    return UNITY_END();
}
