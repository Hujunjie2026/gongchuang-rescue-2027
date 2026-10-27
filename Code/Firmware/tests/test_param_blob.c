/**
 * @file test_param_blob.c
 * @brief param_blob（Flash 参数记录格式）的电脑端单元测试。
 *
 * seam：记录字节 ⇄ 参数数组、两扇区选择，与 W25Q16 读写分开（AI 自定，见提交说明）。
 * 期望字节按 param_blob.h 的格式手工拼出；CRC 用已有 crc16_ccitt（它有独立向量测试 test_crc16）。
 */
#include "unity.h"
#include "param_blob.h"
#include "crc16.h"

#include <string.h>

/** @brief Unity 在每个测试前调用。 */
void setUp(void)
{
}

/** @brief Unity 在每个测试后调用。 */
void tearDown(void)
{
}

/** @brief 编码字节布局：magic、序号、个数、保留 0、id、值（负数补码）、CRC。 */
static void test_encode_layout(void)
{
    const param_entry_t e[2] = {{0x0004, 15}, {0x0101, -2}};
    uint8_t b[PARAM_BLOB_MAX_LEN];
    size_t n = param_blob_encode(e, 2, 7, b, sizeof b);
    TEST_ASSERT_EQUAL_size_t(12 + 12 + 2, n);
    const uint8_t want[24] = {0x50, 0x52, 0x4D, 0x31, 7, 0, 0, 0, 2, 0, 0, 0,
                              0x04, 0x00, 15, 0, 0, 0, 0x01, 0x01, 0xFE, 0xFF, 0xFF, 0xFF};
    TEST_ASSERT_EQUAL_HEX8_ARRAY(want, b, 24);
    uint16_t crc = crc16_ccitt(0xFFFF, b, 24);
    TEST_ASSERT_EQUAL_HEX8((uint8_t)crc, b[24]);
    TEST_ASSERT_EQUAL_HEX8((uint8_t)(crc >> 8), b[25]);
}

/** @brief 编码后解码取回相同内容；后面跟着的多余字节（例如 Flash 里的 0xFF）不影响。 */
static void test_roundtrip_with_trailing_bytes(void)
{
    const param_entry_t e[3] = {{1, 50}, {0x0101, 1200}, {0xFFFF, INT32_MIN}};
    uint8_t b[PARAM_BLOB_MAX_LEN + 16];
    memset(b, 0xFF, sizeof b);
    size_t n = param_blob_encode(e, 3, 0xFFFFFFFFu, b, PARAM_BLOB_MAX_LEN);
    TEST_ASSERT_TRUE(n > 0);
    param_entry_t out[PARAM_BLOB_MAX];
    size_t cnt = 0;
    uint32_t seq = 0;
    TEST_ASSERT_TRUE(param_blob_decode(b, sizeof b, out, &cnt, &seq));
    TEST_ASSERT_EQUAL_size_t(3, cnt);
    TEST_ASSERT_EQUAL_UINT32(0xFFFFFFFFu, seq);
    // 逐字段比较（结构体 id 和 value 之间有 2 字节填充，不能整块比内存）
    for (size_t i = 0; i < 3; i++)
    {
        TEST_ASSERT_EQUAL_UINT16(e[i].id, out[i].id);
        TEST_ASSERT_EQUAL_INT32(e[i].value, out[i].value);
    }
}

/** @brief 擦除后的扇区（全 0xFF）、改了一个字节、截短，都判为无效。 */
static void test_decode_rejects_erased_corrupt_and_short(void)
{
    uint8_t b[PARAM_BLOB_MAX_LEN];
    param_entry_t out[PARAM_BLOB_MAX];
    size_t cnt = 0;
    uint32_t seq = 0;
    memset(b, 0xFF, sizeof b);
    TEST_ASSERT_FALSE(param_blob_decode(b, sizeof b, out, &cnt, &seq));

    const param_entry_t e[1] = {{1, 50}};
    size_t n = param_blob_encode(e, 1, 1, b, sizeof b);
    b[14] ^= 0x01; // 改值的一个位：CRC 对不上
    TEST_ASSERT_FALSE(param_blob_decode(b, n, out, &cnt, &seq));
    b[14] ^= 0x01;
    TEST_ASSERT_TRUE(param_blob_decode(b, n, out, &cnt, &seq));
    TEST_ASSERT_FALSE(param_blob_decode(b, n - 1, out, &cnt, &seq)); // 少了 CRC 的一个字节
}

/** @brief 个数字段超限（> 32）判为无效，不会越界读；编码时个数超限或容量不够返回 0。 */
static void test_count_limits(void)
{
    uint8_t b[PARAM_BLOB_MAX_LEN];
    param_entry_t e[PARAM_BLOB_MAX + 1];
    memset(e, 0, sizeof e);
    TEST_ASSERT_EQUAL_size_t(0, param_blob_encode(e, PARAM_BLOB_MAX + 1, 1, b, sizeof b));
    TEST_ASSERT_EQUAL_size_t(0, param_blob_encode(e, 2, 1, b, 25));
    TEST_ASSERT_EQUAL_size_t(PARAM_BLOB_MAX_LEN, param_blob_encode(e, PARAM_BLOB_MAX, 1, b, sizeof b));

    // 手工把个数改成 33（同时它的 CRC 也不对，但个数检查在前，保证不越界）
    b[8] = PARAM_BLOB_MAX + 1;
    param_entry_t out[PARAM_BLOB_MAX];
    size_t cnt = 0;
    uint32_t seq = 0;
    TEST_ASSERT_FALSE(param_blob_decode(b, sizeof b, out, &cnt, &seq));
}

/** @brief 两扇区选择：只有一边有效取那边；都有效取序号新的，序号回绕（0xFFFFFFFF → 0）也对。 */
static void test_pick(void)
{
    TEST_ASSERT_EQUAL_INT(-1, param_blob_pick(false, 0, false, 0));
    TEST_ASSERT_EQUAL_INT(0, param_blob_pick(true, 5, false, 9));
    TEST_ASSERT_EQUAL_INT(1, param_blob_pick(false, 5, true, 1));
    TEST_ASSERT_EQUAL_INT(1, param_blob_pick(true, 5, true, 6));
    TEST_ASSERT_EQUAL_INT(0, param_blob_pick(true, 6, true, 5));
    TEST_ASSERT_EQUAL_INT(1, param_blob_pick(true, 0xFFFFFFFFu, true, 0));
    TEST_ASSERT_EQUAL_INT(0, param_blob_pick(true, 3, true, 3));
}

/** @brief 测试入口。 @return Unity 失败计数 */
int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_encode_layout);
    RUN_TEST(test_roundtrip_with_trailing_bytes);
    RUN_TEST(test_decode_rejects_erased_corrupt_and_short);
    RUN_TEST(test_count_limits);
    RUN_TEST(test_pick);
    return UNITY_END();
}
