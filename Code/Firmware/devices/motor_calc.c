/**
 * @file motor_calc.c
 * @brief 占空比 → CCR 映射的实现，接口与衰减模式选择理由见 motor_calc.h，行为规格见 tests/test_motor_calc.c。
 */
#include "motor_calc.h"

motor_ccr_t motor_calc_ccr(int32_t duty_permille, uint32_t period_ticks)
{
    // 慢衰减：驱动方向那一侧的输入恒高；另一侧高电平期间两下管导通（刹车续流），
    // 低电平期间才驱动，所以它的高电平比例是 (1000 − |duty|)‰
    // 先钳位再取绝对值：钳位后 |duty| ≤ 1000，也避开了 −INT32_MIN 的有符号溢出
    if (duty_permille > MOTOR_DUTY_FULL_PERMILLE)
    {
        duty_permille = MOTOR_DUTY_FULL_PERMILLE;
    }
    else if (duty_permille < -MOTOR_DUTY_FULL_PERMILLE)
    {
        duty_permille = -MOTOR_DUTY_FULL_PERMILLE;
    }
    uint32_t mag = (uint32_t)(duty_permille < 0 ? -duty_permille : duty_permille);
    // period_ticks ≤ 1 000 000 时乘积 ≤ 1e9，不会溢出 uint32
    uint32_t pwm = period_ticks * (MOTOR_DUTY_FULL_PERMILLE - mag) / MOTOR_DUTY_FULL_PERMILLE;

    motor_ccr_t ccr;
    if (duty_permille == 0)
    {
        // 滑行：IN1 = IN2 = 0（不用 1/1 刹车，用户需求指定）
        ccr.in1 = 0u;
        ccr.in2 = 0u;
    }
    else if (duty_permille > 0)
    {
        // 正转（AT8236 OUT1 → OUT2）：IN1 = 1，IN2 = PWM
        ccr.in1 = period_ticks;
        ccr.in2 = pwm;
    }
    else
    {
        // 反转（OUT2 → OUT1）：IN1 = PWM，IN2 = 1
        ccr.in1 = pwm;
        ccr.in2 = period_ticks;
    }
    return ccr;
}
