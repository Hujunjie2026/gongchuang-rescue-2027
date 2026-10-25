/**
 * @file test_crc16.c
 * @brief crc16_ccitt() 的电脑端单元测试（第 3 项 seam A，2026-10-25 与用户确认）。
 *
 * 期望值的独立来源：CRC 参数目录的标准校验值，以及 protocol/vectors/crc16_ccitt_false.txt
 * （由 CPython binascii.crc_hqx 生成，与 Python 端共用）。
 */
#include "unity.h"
#include "vec_util.h"
#include "crc16.h"

#include <stdio.h>
#include <string.h>

/** @brief Unity 在每个测试前调用：被测函数无状态，不需要准备。 */
void setUp(void)
{
}

/** @brief Unity 在每个测试后调用：没有需要释放的资源。 */
void tearDown(void)
{
}

/** @brief 标准校验值：ASCII "123456789" → 0x29B1（CRC-16/CCITT-FALSE 的 check value）。 */
static void test_check_value(void)
{
    const char *s = "123456789";
    TEST_ASSERT_EQUAL_HEX16(0x29B1, crc16_ccitt(CRC16_CCITT_INIT, (const uint8_t *)s, strlen(s)));
}

/** @brief 金标准向量文件里的每一行都要算对（与 Python 端共用同一个文件）。 */
static void test_golden_vectors(void)
{
    FILE *f = fopen(VECTORS_DIR "/crc16_ccitt_false.txt", "r");
    TEST_ASSERT_NOT_NULL_MESSAGE(f, "cannot open crc16 vector file");
    char line[512];
    int checked = 0;
    while (fgets(line, sizeof line, f) != NULL)
    {
        // 跳过注释和空行
        if (line[0] == '#' || line[0] == '\n')
        {
            continue;
        }
        char hex[300];
        unsigned expect;
        TEST_ASSERT_EQUAL_INT(2, sscanf(line, "%299s %x", hex, &expect));
        uint8_t data[150];
        size_t n = vec_hex_to_bytes(hex, data, sizeof data);
        TEST_ASSERT_EQUAL_HEX16_MESSAGE(expect, crc16_ccitt(CRC16_CCITT_INIT, data, n), hex);
        checked++;
    }
    fclose(f);
    // 防止文件被误清空后测试「空转通过」
    TEST_ASSERT_TRUE(checked >= 6);
}

/** @brief 分段计算：把 "123456789" 拆成 "1234" + "56789" 两次喂入，结果与整段一样是 0x29B1。 */
static void test_segmented_equals_whole(void)
{
    const uint8_t *s = (const uint8_t *)"123456789";
    uint16_t crc = crc16_ccitt(CRC16_CCITT_INIT, s, 4);
    crc = crc16_ccitt(crc, s + 4, 5);
    TEST_ASSERT_EQUAL_HEX16(0x29B1, crc);
}

/**
 * @brief 测试入口：依次运行本文件的全部测试。
 * @return 失败的测试个数，0 表示全部通过（ctest 据此判定）
 */
int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_check_value);
    RUN_TEST(test_golden_vectors);
    RUN_TEST(test_segmented_equals_whole);
    return UNITY_END();
}
