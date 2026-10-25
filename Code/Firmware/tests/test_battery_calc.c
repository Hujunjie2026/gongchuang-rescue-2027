/**
 * @file test_battery_calc.c
 * @brief battery_calc_mv() 的电脑端单元测试（seam D，2026-10-25 与用户确认）。
 *
 * 期望值按 VIN = ADC × 3.3 × 11 / 4095（D157B 原理图 R9 10k / R1 1k）手算，挑能整除的码值。
 */
#include "unity.h"
#include "battery_calc.h"

/** @brief Unity 在每个测试前调用：被测函数无状态，不需要准备。 */
void setUp(void)
{
}

/** @brief Unity 在每个测试后调用：没有需要释放的资源。 */
void tearDown(void)
{
}

/** @brief 码值 1365 = 4095 / 3 → ADC 引脚 1.1 V → 电池 1.1 × 11 = 12.1 V。 */
static void test_one_third_scale_is_12100_mv(void)
{
    TEST_ASSERT_EQUAL_UINT32(12100u, battery_calc_mv(1365u));
}

/** @brief 两端：0 → 0 mV；满量程 4095 → 3.3 V × 11 = 36.3 V。 */
static void test_zero_and_full_scale(void)
{
    TEST_ASSERT_EQUAL_UINT32(0u, battery_calc_mv(0u));
    TEST_ASSERT_EQUAL_UINT32(36300u, battery_calc_mv(4095u));
}

/** @brief 超过 12 位的输入（不应出现，例如数据被改坏）按满量程处理，不会算出离谱的大数。 */
static void test_out_of_range_raw_is_clamped(void)
{
    TEST_ASSERT_EQUAL_UINT32(36300u, battery_calc_mv(4096u));
    TEST_ASSERT_EQUAL_UINT32(36300u, battery_calc_mv(0xFFFFFFFFu));
}

/**
 * @brief 测试入口：依次运行本文件的全部测试。
 * @return 失败的测试个数，0 表示全部通过（ctest 据此判定）
 */
int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_one_third_scale_is_12100_mv);
    RUN_TEST(test_zero_and_full_scale);
    RUN_TEST(test_out_of_range_raw_is_clamped);
    return UNITY_END();
}
