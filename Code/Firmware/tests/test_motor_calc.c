/**
 * @file test_motor_calc.c
 * @brief motor_calc_ccr() 的电脑端单元测试（seam A，2026-10-25 与用户确认）。
 *
 * 周期取本工程 TIM1 的 16800 tick（168 MHz / 16800 = 10 kHz，README §1.6）。
 * 期望值按 AT8236 芯片手册 p.5「功能逻辑表」的慢衰减接法手算：
 *   正转 IN1 恒高、IN2 高电平占 (1000 − duty)‰；反转对称；0 为滑行。
 */
#include "unity.h"
#include "motor_calc.h"

/** 本工程 TIM1 的 PWM 周期（ARR + 1），单位 tick */
#define PERIOD 16800u

/** @brief Unity 在每个测试前调用：被测函数无状态，不需要准备。 */
void setUp(void)
{
}

/** @brief Unity 在每个测试后调用：没有需要释放的资源。 */
void tearDown(void)
{
}

/** @brief 正转 300‰：IN1 恒高（CCR = 周期），IN2 高电平 700‰ = 16800 × 0.7 = 11760。 */
static void test_forward_holds_in1_high_and_pwms_in2(void)
{
    motor_ccr_t c = motor_calc_ccr(300, PERIOD);

    TEST_ASSERT_EQUAL_UINT32(16800u, c.in1);
    TEST_ASSERT_EQUAL_UINT32(11760u, c.in2);
}

/** @brief 反转 300‰：与正转对称，IN2 恒高，IN1 高电平 700‰ = 11760。 */
static void test_reverse_holds_in2_high_and_pwms_in1(void)
{
    motor_ccr_t c = motor_calc_ccr(-300, PERIOD);

    TEST_ASSERT_EQUAL_UINT32(11760u, c.in1);
    TEST_ASSERT_EQUAL_UINT32(16800u, c.in2);
}

/** @brief 占空比 0：两路都恒低（IN1 = IN2 = 0），芯片手册 p.5 的「滑行」。 */
static void test_zero_duty_coasts_with_both_inputs_low(void)
{
    motor_ccr_t c = motor_calc_ccr(0, PERIOD);

    TEST_ASSERT_EQUAL_UINT32(0u, c.in1);
    TEST_ASSERT_EQUAL_UINT32(0u, c.in2);
}

/** @brief 满量程 ±1000‰：驱动侧恒高、另一侧恒低，即芯片手册 p.5 的「正向」(1,0) 和「反向」(0,1)。 */
static void test_full_scale_drives_continuously(void)
{
    motor_ccr_t fwd = motor_calc_ccr(1000, PERIOD);
    motor_ccr_t rev = motor_calc_ccr(-1000, PERIOD);

    TEST_ASSERT_EQUAL_UINT32(16800u, fwd.in1);
    TEST_ASSERT_EQUAL_UINT32(0u, fwd.in2);
    TEST_ASSERT_EQUAL_UINT32(0u, rev.in1);
    TEST_ASSERT_EQUAL_UINT32(16800u, rev.in2);
}

/** @brief 超出 ±1000‰ 的输入钳位到满量程，包括 int32 最小值（取绝对值会溢出的那个数）。 */
static void test_beyond_full_scale_is_clamped(void)
{
    motor_ccr_t fwd = motor_calc_ccr(1500, PERIOD);
    motor_ccr_t rev = motor_calc_ccr(-5000, PERIOD);
    motor_ccr_t min = motor_calc_ccr(INT32_MIN, PERIOD);

    TEST_ASSERT_EQUAL_UINT32(16800u, fwd.in1);
    TEST_ASSERT_EQUAL_UINT32(0u, fwd.in2);
    TEST_ASSERT_EQUAL_UINT32(0u, rev.in1);
    TEST_ASSERT_EQUAL_UINT32(16800u, rev.in2);
    TEST_ASSERT_EQUAL_UINT32(0u, min.in1);
    TEST_ASSERT_EQUAL_UINT32(16800u, min.in2);
}

/**
 * @brief 测试入口：依次运行本文件的全部测试。
 * @return 失败的测试个数，0 表示全部通过（ctest 据此判定）
 */
int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_forward_holds_in1_high_and_pwms_in2);
    RUN_TEST(test_reverse_holds_in2_high_and_pwms_in1);
    RUN_TEST(test_zero_duty_coasts_with_both_inputs_low);
    RUN_TEST(test_full_scale_drives_continuously);
    RUN_TEST(test_beyond_full_scale_is_clamped);
    return UNITY_END();
}
