/**
 * @file test_dts_uart.c
 * @brief 通过公开字节接口验证《DTS6012M 用户手册》§2、§9.1.3.1 的量程和协议向量。
 */
#include "dts_uart.h"
#include "unity.h"

#include <string.h>

/** @brief Unity 每例前调用，无共享状态。 */
void setUp(void)
{
}

/** @brief Unity 每例后调用，无需释放资源。 */
void tearDown(void)
{
}

/** @brief 对照 §9.1.3.1 的命令字段，以及独立复算的 CRC-16/MODBUS 结果。 */
static void test_start_command(void)
{
    const uint8_t expected[] = {0xA5, 0x03, 0x20, 0x01, 0x00, 0x00, 0x00, 0x02, 0x6E};
    TEST_ASSERT_EQUAL_HEX8_ARRAY(expected, dts_uart_start_frame, sizeof expected);
}

/* §9.1.3.1 第 9 页完整示例：次目标为空，主目标 843 mm，线路 CRC 为 BB D8。 */
static const uint8_t measurement[] = {
    0xA5, 0x03, 0x20, 0x01, 0x00, 0x00, 0x0E, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0x4B, 0x03, 0x5E, 0x00, 0x24, 0x23, 0x01, 0x00, 0xBB, 0xD8};

/** @brief 逐字节输入官方向量，只有第二个 CRC 字节到达时发布距离。 */
static void test_manual_measurement(void)
{
    dts_uart_parser_t parser = {0};
    uint16_t mm = 999;
    for (size_t i = 0; i < sizeof measurement - 1; ++i)
    {
        TEST_ASSERT_FALSE(dts_uart_feed(&parser, measurement[i], &mm));
        TEST_ASSERT_EQUAL_UINT32(0, parser.frames);
        TEST_ASSERT_EQUAL_UINT16(999, mm);
    }
    TEST_ASSERT_TRUE(dts_uart_feed(&parser, measurement[sizeof measurement - 1], &mm));
    TEST_ASSERT_EQUAL_UINT32(1, parser.frames);
    TEST_ASSERT_EQUAL_UINT16(843, mm);
    TEST_ASSERT_EQUAL_UINT32(0, parser.errors);
}

/** @brief 依次喂入指定缓冲区，统计有效输出次数，由 Unity 测试串行调用。
 * @param parser 当前测试实例。 @param bytes 至少有 count 字节的输入。
 * @param count 输入字节数。 @param mm 保存最近有效距离（mm）。 @return 发布次数。
 */
static size_t feed_bytes(dts_uart_parser_t *parser, const uint8_t *bytes, size_t count, uint16_t *mm)
{
    size_t readings = 0;
    for (size_t i = 0; i < count; ++i)
    {
        if (dts_uart_feed(parser, bytes[i], mm))
        {
            ++readings;
        }
    }
    return readings;
}

/* §9.1.3.1 的长度 1 应答；载荷取 00 时独立复算 CRC 得 7C 82。 */
static const uint8_t short_reply[] = {0xA5, 0x03, 0x20, 0x01, 0, 0, 1, 0, 0x7C, 0x82};

/** @brief 短应答仅在收齐后校验，紧接的测量帧仍应发布一次。 */
static void test_short_reply_then_measurement(void)
{
    for (unsigned corrupt = 0; corrupt <= 1; ++corrupt)
    {
        dts_uart_parser_t parser = {0};
        uint16_t mm = 777;
        /* 到达末字节前，两种输入完全相同，均不能提前报错。 */
        TEST_ASSERT_EQUAL_UINT(0, feed_bytes(&parser, short_reply, sizeof short_reply - 1, &mm));
        TEST_ASSERT_EQUAL_UINT32(0, parser.errors);
        const uint8_t last = short_reply[sizeof short_reply - 1] ^ (uint8_t)corrupt;
        TEST_ASSERT_FALSE(dts_uart_feed(&parser, last, &mm));
        TEST_ASSERT_EQUAL_UINT32(corrupt, parser.errors);
        TEST_ASSERT_EQUAL_UINT32(0, parser.frames);
        TEST_ASSERT_EQUAL_UINT16(777, mm);

        /* 短应答的两种校验结果都不能吞掉下一帧。 */
        TEST_ASSERT_EQUAL_UINT(1, feed_bytes(&parser, measurement, sizeof measurement, &mm));
        TEST_ASSERT_EQUAL_UINT32(1, parser.frames);
        TEST_ASSERT_EQUAL_UINT32(corrupt, parser.errors);
        TEST_ASSERT_EQUAL_UINT16(843, mm);
    }
}

/** @brief 损坏的长帧中可能已缓存完整短应答及下一测量帧的开头。 */
static void test_resync_through_short_reply(void)
{
    dts_uart_parser_t parser = {0};
    uint16_t mm = 777;
    /* 截在长帧头后，接短应答和好帧；只有截断的长帧记错。 */
    TEST_ASSERT_EQUAL_UINT(0, feed_bytes(&parser, measurement, 7, &mm));
    TEST_ASSERT_EQUAL_UINT(0, feed_bytes(&parser, short_reply, sizeof short_reply, &mm));
    TEST_ASSERT_EQUAL_UINT(1, feed_bytes(&parser, measurement, sizeof measurement, &mm));
    TEST_ASSERT_EQUAL_UINT32(1, parser.errors);
    TEST_ASSERT_EQUAL_UINT32(1, parser.frames);
    TEST_ASSERT_EQUAL_UINT16(843, mm);
}

/** @brief 对调官方 CRC 两个字节应拒收，随后的原帧仍能通过。 */
static void test_swapped_crc(void)
{
    dts_uart_parser_t parser = {0};
    uint16_t mm = 777;
    const uint8_t reversed[] = {0xD8, 0xBB};
    TEST_ASSERT_EQUAL_UINT(0, feed_bytes(&parser, measurement, sizeof measurement - 2, &mm));
    TEST_ASSERT_EQUAL_UINT(0, feed_bytes(&parser, reversed, sizeof reversed, &mm));
    TEST_ASSERT_EQUAL_UINT32(0, parser.frames);
    TEST_ASSERT_EQUAL_UINT16(777, mm);
    TEST_ASSERT_EQUAL_UINT32(1, parser.errors);
    TEST_ASSERT_EQUAL_UINT(1, feed_bytes(&parser, measurement, sizeof measurement, &mm));
    TEST_ASSERT_EQUAL_UINT16(843, mm);
}

/** @brief 用独立复算的 CRC 固定向量覆盖量程两端、越界及无回波。 */
static void test_primary_range(void)
{
    static const struct
    {
        uint16_t mm;
        uint8_t crc_hi;
        uint8_t crc_lo;
        bool valid;
    } cases[] = {
        {0, 0x38, 0xAE, false},     {199, 0x8E, 0xE3, false},    {200, 0xCE, 0xA3, true},
        {20000, 0x24, 0x02, true},  {20001, 0xE8, 0xC3, false},  {65535, 0x33, 0xEE, false},
        {933, 0x7F, 0x57, true}, /* 主目标低字节为 A5，数据中的帧头不能打断接收。 */
    };
    dts_uart_parser_t parser = {0};
    uint16_t mm = 555;
    for (size_t i = 0; i < sizeof cases / sizeof cases[0]; ++i)
    {
        /* 保持官方示例其余字节，替换主目标的低、高字节及该向量的 CRC。 */
        uint8_t frame[sizeof measurement];
        memcpy(frame, measurement, sizeof frame);
        frame[13] = (uint8_t)cases[i].mm;
        frame[14] = (uint8_t)(cases[i].mm >> 8);
        frame[21] = cases[i].crc_hi;
        frame[22] = cases[i].crc_lo;
        const uint16_t previous = mm;
        TEST_ASSERT_EQUAL_UINT(cases[i].valid, feed_bytes(&parser, frame, sizeof frame, &mm));
        TEST_ASSERT_EQUAL_UINT32(i + 1, parser.frames);
        TEST_ASSERT_EQUAL_UINT16(cases[i].valid ? cases[i].mm : previous, mm);
        TEST_ASSERT_EQUAL_UINT32(0, parser.errors);
    }
}

/** @brief 每个截断位置后紧贴两帧好数据，第一帧也必须找回；无帧头噪声不计错。 */
static void test_resync_after_truncation(void)
{
    const uint8_t noise[] = {0x00, 0xFF, 0x03};
    for (size_t cut = 1; cut < sizeof measurement; ++cut)
    {
        dts_uart_parser_t parser = {0};
        uint16_t mm = 999;
        /* 覆盖半个帧头、半个载荷、缺 CRC 及只缺末字节四类断点。 */
        TEST_ASSERT_EQUAL_UINT(0, feed_bytes(&parser, noise, sizeof noise, &mm));
        TEST_ASSERT_EQUAL_UINT32(0, parser.errors);
        TEST_ASSERT_EQUAL_UINT(0, feed_bytes(&parser, measurement, cut, &mm));
        TEST_ASSERT_EQUAL_UINT(1, feed_bytes(&parser, measurement, sizeof measurement, &mm));
        TEST_ASSERT_EQUAL_UINT16(843, mm);
        TEST_ASSERT_EQUAL_UINT(1, feed_bytes(&parser, measurement, sizeof measurement, &mm));
        TEST_ASSERT_EQUAL_UINT32(1, parser.errors);
    }
}

/** @brief 即使整帧 CRC 正确，也只接收设备号、类型、命令、保留位和长度都匹配的测量应答。 */
static void test_reject_other_headers(void)
{
    /* 依次翻转官方示例头部第 1 至 6 字节的最低位，CRC 独立复算。 */
    const uint16_t checksum[] = {0x6AE5, 0x47E5, 0x4789, 0x2B89, 0x2B19, 0xBB19};
    dts_uart_parser_t parser = {0};
    uint16_t mm = 999;
    for (size_t i = 0; i < sizeof checksum / sizeof checksum[0]; ++i)
    {
        uint8_t frame[sizeof measurement];
        memcpy(frame, measurement, sizeof frame);
        frame[i + 1] ^= 1u;                      /* 各向量只改一个头字段。 */
        frame[21] = (uint8_t)(checksum[i] >> 8); /* 线路 CRC 高字节在前。 */
        frame[22] = (uint8_t)checksum[i];
        TEST_ASSERT_EQUAL_UINT(0, feed_bytes(&parser, frame, sizeof frame, &mm));
        TEST_ASSERT_EQUAL_UINT16(999, mm);
        TEST_ASSERT_EQUAL_UINT32(0, parser.frames);
        TEST_ASSERT_EQUAL_UINT32(i + 1, parser.errors);
    }
}

/** @brief 运行主机测试。 @return Unity 失败数。 */
int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_start_command);
    RUN_TEST(test_manual_measurement);
    RUN_TEST(test_short_reply_then_measurement);
    RUN_TEST(test_resync_through_short_reply);
    RUN_TEST(test_swapped_crc);
    RUN_TEST(test_primary_range);
    RUN_TEST(test_resync_after_truncation);
    RUN_TEST(test_reject_other_headers);
    return UNITY_END();
}
