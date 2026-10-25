/**
 * @file test_maix_link.c
 * @brief MaixCAM2 链路帧层的电脑端单元测试：编码（第 4 项 seam A）与解析器（seam B），
 *        2026-10-26 与用户确认。
 *
 * 期望值的独立来源：protocol/vectors/maix_frames.txt、maix_parse.txt，与 Python 端共用。
 * 它们由 gen_maix_vectors.py 按协议表逐字段 struct 拼接、CRC 由 CPython binascii 计算，
 * 解析器场景的期望值按协议规则手算，不依赖本实现。
 */
#include "unity.h"
#include "vec_util.h"
#include "maix_link.h"

#include <stdio.h>
#include <string.h>

/** 记录器最多记几次回调：向量里单个场景最多交出 4 帧，留余量 */
#define SPY_MAX_FRAMES 8

/**
 * 向量文件一行的上限（字符）：最长的 max_payload 场景约 1050 字符
 * （256 字节帧 512 + 期望 payload 494 + 名字与统计值），取 4096 留余量
 */
#define VEC_LINE_MAX 4096
/** 「输入」「期望帧」两个字段各自的上限（字符）；sscanf 宽度 %2047s 与之对应，留 1 个给 NUL */
#define VEC_FIELD_MAX 2048

/** 解析器测试用：记录每次好帧回调 */
typedef struct
{
    int calls;                         /**< 回调次数 */
    uint8_t id[SPY_MAX_FRAMES];                      /**< 每次回调的 msg_id */
    uint8_t seq[SPY_MAX_FRAMES];                     /**< 每次回调的 seq */
    size_t len[SPY_MAX_FRAMES];                      /**< 每次回调的 payload 长度 */
    uint8_t payload[SPY_MAX_FRAMES][MAIX_MAX_PAYLOAD]; /**< 每次回调的 payload 拷贝 */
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
    if (spy.calls < SPY_MAX_FRAMES)
    {
        spy.id[spy.calls] = id;
        spy.seq[spy.calls] = seq;
        spy.len[spy.calls] = len;
        memcpy(spy.payload[spy.calls], payload, len);
    }
    spy.calls++;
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

/**
 * @brief 测试辅助：把向量里的分段输入（各段十六进制以 | 分隔）逐段喂入解析器，模拟半帧与粘包。
 * @param chunks 例如 "AA55|0181..."；会被 strtok 改写（strtok 不可重入，只在单线程测试里用）
 */
static void feed_chunks(char *chunks)
{
    // 一段最多是两帧粘包（sticky_two 场景），所以容量取两帧上限
    uint8_t buf[2 * MAIX_MAX_FRAME];
    // 每段单独一次 maix_rx_feed：段与段之间的边界就是「一次 DMA/IDLE 收到的字节」
    for (char *tok = strtok(chunks, "|"); tok != NULL; tok = strtok(NULL, "|"))
    {
        size_t n = vec_hex_to_bytes(tok, buf, sizeof buf);
        maix_rx_feed(&rx, buf, n, on_frame, NULL);
    }
}

/**
 * @brief 测试辅助：核对记录器收到的帧与向量里的期望帧（msg_id:seq:payload 以 , 分隔，无帧写 -）。
 * @param frames 期望帧文本；会被 strtok 改写（strtok 不可重入，只在单线程测试里用）
 * @param name   场景名，断言失败时作为提示
 */
static void check_frames(char *frames, const char *name)
{
    int k = 0;
    // "-" 表示这个场景一帧都不应交出
    if (strcmp(frames, "-") != 0)
    {
        for (char *tok = strtok(frames, ","); tok != NULL; tok = strtok(NULL, ","))
        {
            unsigned id;
            unsigned seq;
            char payload_hex[2 * MAIX_MAX_PAYLOAD + 1];
            // %494s：payload 最多 247 字节 = 494 个十六进制字符，与 payload_hex 容量一致
            int fields = sscanf(tok, "%x:%u:%494s", &id, &seq, payload_hex);
            TEST_ASSERT_EQUAL_INT_MESSAGE(3, fields, name);
            TEST_ASSERT_TRUE_MESSAGE(k < SPY_MAX_FRAMES, name);
            uint8_t expect[MAIX_MAX_PAYLOAD];
            size_t plen = vec_hex_to_bytes(payload_hex, expect, sizeof expect);
            TEST_ASSERT_EQUAL_HEX8_MESSAGE(id, spy.id[k], name);
            TEST_ASSERT_EQUAL_UINT8_MESSAGE(seq, spy.seq[k], name);
            TEST_ASSERT_EQUAL_size_t_MESSAGE(plen, spy.len[k], name);
            if (plen > 0)
            {
                TEST_ASSERT_EQUAL_HEX8_ARRAY_MESSAGE(expect, spy.payload[k], plen, name);
            }
            k++;
        }
    }
    TEST_ASSERT_EQUAL_INT_MESSAGE(k, spy.calls, name);
}

/**
 * @brief 解析器场景（与 Python 端共用 maix_parse.txt）：半帧、粘包、垃圾字节后重同步、CRC 错、
 *        len 超限、payload 上限、版本不符、seq 跳号/回绕/旧帧。
 *        每个场景用一个新解析器，核对交出的帧和五项统计值。
 */
static void test_parse_scenarios(void)
{
    FILE *f = fopen(VECTORS_DIR "/maix_parse.txt", "r");
    TEST_ASSERT_NOT_NULL_MESSAGE(f, "cannot open maix_parse vector file");
    static char line[VEC_LINE_MAX];
    int checked = 0;
    while (fgets(line, sizeof line, f) != NULL)
    {
        if (line[0] == '#' || line[0] == '\n')
        {
            continue;
        }
        static char chunks[VEC_FIELD_MAX];
        static char frames[VEC_FIELD_MAX];
        char name[64]; // 场景名是短英文标识，sscanf 宽度 %63s 与之对应
        unsigned good;
        unsigned crc;
        unsigned ver;
        unsigned lost;
        unsigned skipped;
        int fields = sscanf(line, "%63s %2047s %2047s %u %u %u %u %u", name, chunks, frames,
                            &good, &crc, &ver, &lost, &skipped);
        TEST_ASSERT_EQUAL_INT_MESSAGE(8, fields, line);

        // 每个场景从干净状态开始，与 Unity 每个测试前的 setUp 相同
        setUp();
        feed_chunks(chunks);
        check_frames(frames, name);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(good, rx.stats.good_frames, name);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(crc, rx.stats.crc_errors, name);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(ver, rx.stats.ver_errors, name);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(lost, rx.stats.lost_frames, name);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(skipped, rx.stats.skipped_bytes, name);
        checked++;
    }
    fclose(f);
    // 向量文件不能被意外清空：至少要有 16 个场景
    TEST_ASSERT_TRUE(checked >= 16);
}

/**
 * @brief 测试入口：依次运行本文件的全部测试。
 * @return 失败的测试个数，0 表示全部通过（ctest 据此判定）
 */
int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_encode_golden_vectors);
    RUN_TEST(test_parse_scenarios);
    return UNITY_END();
}
