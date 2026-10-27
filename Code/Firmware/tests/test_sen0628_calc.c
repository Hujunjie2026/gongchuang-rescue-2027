/**
 * @file test_sen0628_calc.c
 * @brief sen0628_calc 的电脑端单元测试：命令包组帧、应答头解析、距离解包。
 *
 * seam：包字节流 ↔ 字段，与 I²C 收发和「状态 0xFF 轮询」时序分开（AI 自定，见提交说明）。
 * 期望字节按 DFRobot_MatrixLidar.cpp（commit 058db6ca）getAllData / setRangingMode 手工推出。
 */
#include "unity.h"
#include "sen0628_calc.h"

/** @brief Unity 在每个测试前调用：被测函数无状态。 */
void setUp(void)
{
}

/** @brief Unity 在每个测试后调用：无资源。 */
void tearDown(void)
{
}

/** @brief ALLData 无参数：55 00 01 02（参数个数字段 = 0 + 1）。 */
static void test_build_alldata(void)
{
    uint8_t b[SEN0628_CMD_MAX];
    TEST_ASSERT_EQUAL_size_t(4, sen0628_build_cmd(SEN0628_CMD_ALLDATA, NULL, 0, b));
    const uint8_t want[4] = {0x55, 0x00, 0x01, 0x02};
    TEST_ASSERT_EQUAL_HEX8_ARRAY(want, b, 4);
}

/** @brief 设置 8×8：55 00 05 01 00 00 00 08（4 字节参数 + 1 = 5）。 */
static void test_build_set_mode_8x8(void)
{
    uint8_t b[SEN0628_CMD_MAX];
    TEST_ASSERT_EQUAL_size_t(8, sen0628_build_set_mode(8, b));
    const uint8_t want[8] = {0x55, 0x00, 0x05, 0x01, 0x00, 0x00, 0x00, 0x08};
    TEST_ASSERT_EQUAL_HEX8_ARRAY(want, b, 8);
}

/** @brief 非法输入：模式只能 4 / 8；参数超过 4 字节拒绝。 */
static void test_build_rejects_bad_input(void)
{
    uint8_t b[SEN0628_CMD_MAX];
    const uint8_t args[5] = {0};
    TEST_ASSERT_EQUAL_size_t(0, sen0628_build_set_mode(6, b));
    TEST_ASSERT_EQUAL_size_t(0, sen0628_build_cmd(1, args, 5, b));
    TEST_ASSERT_EQUAL_size_t(0, sen0628_build_cmd(1, NULL, 2, b));
}

/** @brief 成功应答：53 | 02 80 00 → OK，长度 128。 */
static void test_parse_head_ok(void)
{
    const uint8_t tail[3] = {0x02, 0x80, 0x00};
    uint16_t len = 0;
    TEST_ASSERT_EQUAL_INT(SEN0628_RESP_OK, sen0628_parse_head(0x53, tail, SEN0628_CMD_ALLDATA, &len));
    TEST_ASSERT_EQUAL_UINT16(128, len);
}

/** @brief 失败应答：63 | 01 01 00 → FAIL，长度 1（错误码在数据里）。 */
static void test_parse_head_fail(void)
{
    const uint8_t tail[3] = {0x01, 0x01, 0x00};
    uint16_t len = 0;
    TEST_ASSERT_EQUAL_INT(SEN0628_RESP_FAIL, sen0628_parse_head(0x63, tail, SEN0628_CMD_SETMODE, &len));
    TEST_ASSERT_EQUAL_UINT16(1, len);
}

/** @brief 命令码不符、状态字节非法、长度超过 128 都判为包错，且不改写 len。 */
static void test_parse_head_bad(void)
{
    uint16_t len = 7;
    const uint8_t wrong_cmd[3] = {0x01, 0x80, 0x00};
    const uint8_t too_long[3] = {0x02, 0x81, 0x00};
    const uint8_t ok_tail[3] = {0x02, 0x80, 0x00};
    TEST_ASSERT_EQUAL_INT(SEN0628_RESP_BAD, sen0628_parse_head(0x53, wrong_cmd, 2, &len));
    TEST_ASSERT_EQUAL_INT(SEN0628_RESP_BAD, sen0628_parse_head(0x53, too_long, 2, &len));
    TEST_ASSERT_EQUAL_INT(SEN0628_RESP_BAD, sen0628_parse_head(0x00, ok_tail, 2, &len));
    TEST_ASSERT_EQUAL_UINT16(7, len);
}

/** @brief 距离 uint16 小端、行优先：E8 03 → 1000 mm，FF FF → 65535。 */
static void test_unpack(void)
{
    const uint8_t data[6] = {0xE8, 0x03, 0x14, 0x00, 0xFF, 0xFF};
    uint16_t mm[3];
    sen0628_unpack(data, 3, mm);
    TEST_ASSERT_EQUAL_UINT16(1000, mm[0]);
    TEST_ASSERT_EQUAL_UINT16(20, mm[1]);
    TEST_ASSERT_EQUAL_UINT16(65535, mm[2]);
}

/** @brief 测试入口。 @return Unity 失败计数 */
int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_build_alldata);
    RUN_TEST(test_build_set_mode_8x8);
    RUN_TEST(test_build_rejects_bad_input);
    RUN_TEST(test_parse_head_ok);
    RUN_TEST(test_parse_head_fail);
    RUN_TEST(test_parse_head_bad);
    RUN_TEST(test_unpack);
    return UNITY_END();
}
