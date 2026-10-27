/**
 * @file test_bmi323_calc.c
 * @brief bmi323_calc 的电脑端单元测试：组帧字节序、6 轴数据解析、量程换算。
 *
 * seam：寄存器字节流 ↔ 结构体 / 物理量，与 I²C 收发分开（AI 自定，见提交说明）。
 * 解析用例取自 2026-10-27 实测读数 `i2c xfer 1 4A 1000 10 12` → 62FEA03CE2EC9CFFA8FFF1FF（量程 ±2 g / ±250 dps）。
 */
#include "unity.h"
#include "bmi323_calc.h"

/** @brief Unity 在每个测试前调用：被测函数无状态。 */
void setUp(void)
{
}

/** @brief Unity 在每个测试后调用：无资源。 */
void tearDown(void)
{
}

/** @brief 读地址帧是小端：0x0010 → 10 00。 */
static void test_addr_frame_is_little_endian(void)
{
    uint8_t b[2];
    bmi323_addr_frame(0x0010u, b);
    TEST_ASSERT_EQUAL_HEX8(0x10, b[0]);
    TEST_ASSERT_EQUAL_HEX8(0x00, b[1]);
    bmi323_addr_frame(0x1234u, b);
    TEST_ASSERT_EQUAL_HEX8(0x34, b[0]);
    TEST_ASSERT_EQUAL_HEX8(0x12, b[1]);
}

/** @brief 写帧 = 地址小端 + 值小端：设普通模式 REG 0x0005 = 2 → 05 00 02 00。 */
static void test_write_frame(void)
{
    uint8_t b[4];
    bmi323_write_frame(BMI323_REG_MODE, BMI323_MODE_NORMAL, b);
    const uint8_t want[4] = {0x05, 0x00, 0x02, 0x00};
    TEST_ASSERT_EQUAL_HEX8_ARRAY(want, b, 4);
}

/** @brief 实测 VID 读回 43 33 → 0x3343。 */
static void test_u16_vid(void)
{
    const uint8_t b[2] = {0x43, 0x33};
    TEST_ASSERT_EQUAL_HEX16(BMI323_VID, bmi323_u16(b));
}

/** @brief 实测 12 字节解析成 6 个有符号数。 */
static void test_parse6_real_sample(void)
{
    const uint8_t b[12] = {0x62, 0xFE, 0xA0, 0x3C, 0xE2, 0xEC, 0x9C, 0xFF, 0xA8, 0xFF, 0xF1, 0xFF};
    bmi323_raw_t r;
    bmi323_parse6(b, &r);
    TEST_ASSERT_EQUAL_INT16(-414, r.acc[0]);
    TEST_ASSERT_EQUAL_INT16(15520, r.acc[1]);
    TEST_ASSERT_EQUAL_INT16(-4894, r.acc[2]);
    TEST_ASSERT_EQUAL_INT16(-100, r.gyr[0]);
    TEST_ASSERT_EQUAL_INT16(-88, r.gyr[1]);
    TEST_ASSERT_EQUAL_INT16(-15, r.gyr[2]);
}

/** @brief ±2 g：15520 × 2000 / 32768 = 947.27 → 947 mg；−4894 → −298.7 → −299（负数也四舍五入）。 */
static void test_acc_mg_2g(void)
{
    TEST_ASSERT_EQUAL_INT32(947, bmi323_acc_mg(15520, 0));
    TEST_ASSERT_EQUAL_INT32(-299, bmi323_acc_mg(-4894, 0));
    TEST_ASSERT_EQUAL_INT32(-25, bmi323_acc_mg(-414, 0));
}

/** @brief 满量程两端：±16 g 时 −32768 → −16000 mg，32767 → 15999.5 → 16000。 */
static void test_acc_mg_extremes(void)
{
    TEST_ASSERT_EQUAL_INT32(-16000, bmi323_acc_mg(-32768, 3));
    TEST_ASSERT_EQUAL_INT32(16000, bmi323_acc_mg(32767, 3));
    TEST_ASSERT_EQUAL_INT32(0, bmi323_acc_mg(0, 2));
}

/** @brief ±250 dps：−100 × 250000 / 32768 = −762.9 → −763 mdps；±2000 dps 两端不溢出 32 位中间量。 */
static void test_gyr_mdps(void)
{
    TEST_ASSERT_EQUAL_INT32(-763, bmi323_gyr_mdps(-100, 1));
    TEST_ASSERT_EQUAL_INT32(-2000000, bmi323_gyr_mdps(-32768, 4));
    TEST_ASSERT_EQUAL_INT32(1999939, bmi323_gyr_mdps(32767, 4)); // 32767 × 2e6 / 32768 = 1999938.96
}

/** @brief 量程代码越界按最大量程：加速度 9 → ±16 g，角速度 9 → ±2000 dps。 */
static void test_range_code_out_of_range_uses_max(void)
{
    TEST_ASSERT_EQUAL_INT32(bmi323_acc_mg(1000, 3), bmi323_acc_mg(1000, 9));
    TEST_ASSERT_EQUAL_INT32(bmi323_gyr_mdps(1000, 4), bmi323_gyr_mdps(1000, 9));
}

/** @brief 测试入口。 @return Unity 失败计数 */
int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_addr_frame_is_little_endian);
    RUN_TEST(test_write_frame);
    RUN_TEST(test_u16_vid);
    RUN_TEST(test_parse6_real_sample);
    RUN_TEST(test_acc_mg_2g);
    RUN_TEST(test_acc_mg_extremes);
    RUN_TEST(test_gyr_mdps);
    RUN_TEST(test_range_code_out_of_range_uses_max);
    return UNITY_END();
}
