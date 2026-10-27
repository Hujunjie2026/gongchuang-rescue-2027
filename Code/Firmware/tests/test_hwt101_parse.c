/**
 * @file test_hwt101_parse.c
 * @brief hwt101_parse 的电脑端单元测试：找帧头、校验和、跨包、假帧头、换算。
 *
 * seam：字节流 → 帧回调，与 USART3 DMA 接收分开（AI 自定，见提交说明）。
 * 帧按 hwt101_parse.h 引用的官方 SDK 格式手工拼出：0x55 | 类型 | 4 × int16 小端 | 前 10 字节和的低 8 位。
 */
#include "unity.h"
#include "hwt101_parse.h"

#include <string.h>

/** @brief Unity 在每个测试前调用。 */
void setUp(void)
{
}

/** @brief Unity 在每个测试后调用。 */
void tearDown(void)
{
}

/** 回调收集到的帧 */
static hwt101_frame_t got[8];
static int n_got;

/**
 * @brief 测试回调：存下帧。
 * @param f   帧
 * @param ctx 未用
 */
static void on_frame(const hwt101_frame_t *f, void *ctx)
{
    (void)ctx;
    if (n_got < 8)
    {
        got[n_got] = *f;
    }
    n_got++;
}

/**
 * @brief 拼一帧。
 * @param type 类型
 * @param d    4 个值
 * @param out  输出 11 字节
 */
static void make_frame(uint8_t type, const int16_t d[4], uint8_t out[11])
{
    out[0] = 0x55;
    out[1] = type;
    for (int k = 0; k < 4; k++)
    {
        out[2 + 2 * k] = (uint8_t)((uint16_t)d[k] & 0xFF);
        out[3 + 2 * k] = (uint8_t)((uint16_t)d[k] >> 8);
    }
    uint8_t s = 0;
    for (int i = 0; i < 10; i++)
    {
        s = (uint8_t)(s + out[i]);
    }
    out[10] = s;
}

/** @brief 手算的一帧：角度帧 Yaw = 16384（90°）→ 字节与校验和。 */
static void test_known_angle_frame(void)
{
    // 55 53 | 00 00 | 00 00 | 00 40 | 01 00 | 和 = 0x55 + 0x53 + 0x40 + 0x01 = 0xE9
    const uint8_t b[11] = {0x55, 0x53, 0x00, 0x00, 0x00, 0x00, 0x00, 0x40, 0x01, 0x00, 0xE9};
    hwt101_parser_t p;
    hwt101_init(&p);
    n_got = 0;
    hwt101_feed(&p, b, sizeof b, on_frame, NULL);
    TEST_ASSERT_EQUAL_INT(1, n_got);
    TEST_ASSERT_EQUAL_HEX8(HWT101_TYPE_ANGLE, got[0].type);
    TEST_ASSERT_EQUAL_INT16(16384, got[0].d[2]);
    TEST_ASSERT_EQUAL_INT32(9000, hwt101_angle_cdeg(got[0].d[2]));
}

/** @brief 两帧连发、逐字节喂（跨调用拼帧），前面有垃圾字节：垃圾计入 skipped，两帧都收到。 */
static void test_garbage_and_byte_by_byte(void)
{
    uint8_t s[3 + 22];
    s[0] = 0x00;
    s[1] = 0xFF;
    s[2] = 0x12;
    make_frame(HWT101_TYPE_GYRO, (const int16_t[4]){0, 0, -1638, 0}, &s[3]);
    make_frame(HWT101_TYPE_ANGLE, (const int16_t[4]){0, 0, -32768, 0x1234}, &s[14]);
    hwt101_parser_t p;
    hwt101_init(&p);
    n_got = 0;
    for (size_t i = 0; i < sizeof s; i++)
    {
        hwt101_feed(&p, &s[i], 1, on_frame, NULL);
    }
    TEST_ASSERT_EQUAL_INT(2, n_got);
    TEST_ASSERT_EQUAL_INT16(-1638, got[0].d[2]);
    TEST_ASSERT_EQUAL_INT16(-32768, got[1].d[2]);
    TEST_ASSERT_EQUAL_INT16(0x1234, got[1].d[3]);
    TEST_ASSERT_EQUAL_UINT32(2, p.stats.frames);
    TEST_ASSERT_EQUAL_UINT32(3, p.stats.skipped);
    TEST_ASSERT_EQUAL_UINT32(0, p.stats.bad_sum);
}

/** @brief 坏校验和的帧被丢弃，紧跟的好帧照收（只丢 1 字节重找）。 */
static void test_bad_checksum_then_good(void)
{
    uint8_t s[22];
    make_frame(HWT101_TYPE_GYRO, (const int16_t[4]){1, 2, 3, 4}, &s[0]);
    s[10] ^= 0x01;
    make_frame(HWT101_TYPE_GYRO, (const int16_t[4]){5, 6, 7, 8}, &s[11]);
    hwt101_parser_t p;
    hwt101_init(&p);
    n_got = 0;
    hwt101_feed(&p, s, sizeof s, on_frame, NULL);
    TEST_ASSERT_EQUAL_INT(1, n_got);
    TEST_ASSERT_EQUAL_INT16(7, got[0].d[2]);
    TEST_ASSERT_EQUAL_UINT32(1, p.stats.bad_sum);
}

/**
 * @brief 假帧头：帧前面多一个 0x55（例如数据被截断后接上新帧），解析器丢掉它后对齐到真帧。
 *        这一帧的数据字节里也含 0x55，不影响。
 */
static void test_false_header_resync(void)
{
    uint8_t s[1 + 11];
    s[0] = 0x55;
    make_frame(HWT101_TYPE_ANGLE, (const int16_t[4]){0x5555, 0x0055, 100, 0}, &s[1]);
    hwt101_parser_t p;
    hwt101_init(&p);
    n_got = 0;
    hwt101_feed(&p, s, sizeof s, on_frame, NULL);
    TEST_ASSERT_EQUAL_INT(1, n_got);
    TEST_ASSERT_EQUAL_INT16(0x5555, got[0].d[0]);
    TEST_ASSERT_EQUAL_INT16(100, got[0].d[2]);
}

/** @brief 换算：±2000 °/s 满量程、半量程；角度 −180°、+90°、最小分辨率附近。 */
static void test_conversions(void)
{
    TEST_ASSERT_EQUAL_INT32(-2000000, hwt101_gyro_mdps(-32768));
    TEST_ASSERT_EQUAL_INT32(1000000, hwt101_gyro_mdps(16384));
    TEST_ASSERT_EQUAL_INT32(-99976, hwt101_gyro_mdps(-1638)); // −1638 × 2e6 / 32768 = −99975.6 → −99976
    TEST_ASSERT_EQUAL_INT32(-18000, hwt101_angle_cdeg(-32768));
    TEST_ASSERT_EQUAL_INT32(1, hwt101_angle_cdeg(2)); // 2 × 18000 / 32768 = 1.10 → 1
}

/** @brief 测试入口。 @return Unity 失败计数 */
int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_known_angle_frame);
    RUN_TEST(test_garbage_and_byte_by_byte);
    RUN_TEST(test_bad_checksum_then_good);
    RUN_TEST(test_false_header_resync);
    RUN_TEST(test_conversions);
    return UNITY_END();
}
