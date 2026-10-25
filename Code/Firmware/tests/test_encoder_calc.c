/**
 * @file test_encoder_calc.c
 * @brief encoder_calc_delta()（seam B）与 encoder_calc_rpm_x10()（seam C）的电脑端单元测试，2026-10-25 与用户确认。
 *
 * 期望值都是手算的字面量：16 位计数器 65535 之后回到 0；输出轴每转 500 × 4 × 32 = 64000 个计数。
 */
#include "unity.h"
#include "encoder_calc.h"

/** @brief Unity 在每个测试前调用：被测函数无状态，不需要准备。 */
void setUp(void)
{
}

/** @brief Unity 在每个测试后调用：没有需要释放的资源。 */
void tearDown(void)
{
}

/** @brief 不跨回绕：正向 5 → 10 为 +5，反向 10 → 5 为 −5。 */
static void test_delta_without_wrap(void)
{
    TEST_ASSERT_EQUAL_INT32(5, encoder_calc_delta(10u, 5u));
    TEST_ASSERT_EQUAL_INT32(-5, encoder_calc_delta(5u, 10u));
}

/** @brief 跨回绕：正向 65530 → 4 走了 6 + 4 = +10；反向 4 → 65530 为 −10。 */
static void test_delta_across_wrap(void)
{
    TEST_ASSERT_EQUAL_INT32(10, encoder_calc_delta(4u, 65530u));
    TEST_ASSERT_EQUAL_INT32(-10, encoder_calc_delta(65530u, 4u));
}

/** @brief 量程边界：+32767 和 −32768 是能分辨的最大增量。 */
static void test_delta_range_limits(void)
{
    TEST_ASSERT_EQUAL_INT32(32767, encoder_calc_delta(32767u, 0u));
    TEST_ASSERT_EQUAL_INT32(-32768, encoder_calc_delta(0u, 32768u));
}

/** @brief 100 ms 内 6400 个计数 = 0.1 圈 / 0.1 s = 1 r/s = 60.0 rpm → 600；反向为 −600。 */
static void test_rpm_one_rev_per_second(void)
{
    TEST_ASSERT_EQUAL_INT32(600, encoder_calc_rpm_x10(6400, 100000u));
    TEST_ASSERT_EQUAL_INT32(-600, encoder_calc_rpm_x10(-6400, 100000u));
}

/** @brief 时间窗为 0 时返回 0，不做除零。 */
static void test_rpm_zero_window_is_zero(void)
{
    TEST_ASSERT_EQUAL_INT32(0, encoder_calc_rpm_x10(6400, 0u));
}

/**
 * @brief 不能整除时向零取整。按 6400 计数 / 100 ms = 60 rpm 等比例：
 *        1 个计数 = 0.009375 rpm（×10 = 0.09375）→ 0；100 个计数 = 0.9375 rpm（×10 = 9.375）→ 9。
 */
static void test_rpm_truncates_toward_zero(void)
{
    TEST_ASSERT_EQUAL_INT32(0, encoder_calc_rpm_x10(1, 100000u));
    TEST_ASSERT_EQUAL_INT32(9, encoder_calc_rpm_x10(100, 100000u));
    TEST_ASSERT_EQUAL_INT32(-9, encoder_calc_rpm_x10(-100, 100000u));
}

/**
 * @brief 测试入口：依次运行本文件的全部测试。
 * @return 失败的测试个数，0 表示全部通过（ctest 据此判定）
 */
int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_delta_without_wrap);
    RUN_TEST(test_delta_across_wrap);
    RUN_TEST(test_delta_range_limits);
    RUN_TEST(test_rpm_one_rev_per_second);
    RUN_TEST(test_rpm_zero_window_is_zero);
    RUN_TEST(test_rpm_truncates_toward_zero);
    return UNITY_END();
}
