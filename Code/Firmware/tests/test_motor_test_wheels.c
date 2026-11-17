/**
 * @file test_motor_test_wheels.c
 * @brief 无线双履带调试的端到驱动测试。直接调用 TIM6 的生产节拍入口，读 TIM1 比较值，
 *        验证方向、断联、动作上限及比赛锁，见 nrf-link.md 及 T7/T10 实测记录。
 */
#include "unity.h"
#include "motor.h"
#include "motor_hal/tim.h"

uint32_t motor_test_primask;
motor_test_timer_t motor_test_timer;

/** @brief 每次从滑行状态开始；设置 1000 tick 周期，让 CCR 能直接表示千分比。 */
void setUp(void)
{
    TIM1->ARR = 999u;
    motor_stop_all();
}

/** @brief 每个用例结束时原先打开的中断和允许更新的 TIM1 均应恢复。 */
void tearDown(void)
{
    TEST_ASSERT_EQUAL_UINT32(0, motor_test_primask);
    TEST_ASSERT_EQUAL_UINT32(0, TIM1->CR1 & TIM_CR1_UDIS);
}

/** @brief 在主机测试中推进相应次数的真实 1 ms 时基处理；ms 为 0..65535 ms。 */
static void tick(uint32_t ms)
{
    while (ms-- != 0u)
    {
        motor_tick_1ms();
    }
}

/** @brief 检查左右两座 H 桥的四路比较值是否都为滑行状态。仅主机测试使用。 */
static void assert_coasting(void)
{
    TEST_ASSERT_EQUAL_UINT32(0, TIM1->CCR1 | TIM1->CCR2 | TIM1->CCR3 | TIM1->CCR4);
}

/** @brief 仅匹配当前动作的心跳能续期，最后有效心跳 500 ms 后双侧同时停车。 */
static void test_link_loss(void)
{
    TEST_ASSERT_TRUE(motor_test_wheels(41, 100, 150, 5000));
    TEST_ASSERT_EQUAL_UINT32(1000, TIM1->CCR1); // 右 A 原始正向、150‰。
    TEST_ASSERT_EQUAL_UINT32(850, TIM1->CCR2);
    TEST_ASSERT_EQUAL_UINT32(900, TIM1->CCR3); // 左 B 原始负向、100‰。
    TEST_ASSERT_EQUAL_UINT32(1000, TIM1->CCR4);
    tick(400);
    TEST_ASSERT_TRUE(motor_test_keep(41, 1));
    tick(498);
    TEST_ASSERT_FALSE(motor_test_keep(42, 1)); // 错误序号不能延长 500 ms 截止时刻。
    tick(1);
    TEST_ASSERT_EQUAL_UINT32(1000, TIM1->CCR1);
    TEST_ASSERT_EQUAL_UINT32(1000, TIM1->CCR4);
    tick(1);
    assert_coasting();
    TEST_ASSERT_FALSE(motor_test_keep(41, 1)); // 超时后的迟到心跳不能重新起步。
}

/** @brief 首个心跳任意；回绕视作推进；重复心跳只确认且不改截止时间，半区边界及旧包被拒。 */
static void test_heartbeat_sequence(void)
{
    TEST_ASSERT_TRUE(motor_test_wheels(73, 100, 120, 5000));
    tick(300);
    TEST_ASSERT_TRUE(motor_test_keep(73, UINT16_MAX));
    tick(300);
    TEST_ASSERT_TRUE(motor_test_keep(73, 0)); // 65535→0 令截止时间推进至 1100 ms。
    tick(499);
    TEST_ASSERT_FALSE(motor_test_keep(73, UINT16_MAX));
    TEST_ASSERT_FALSE(motor_test_keep(73, 32768u)); // 恰好半圈无法判定先后。
    TEST_ASSERT_TRUE(motor_test_keep(73, 0)); // ACK 可以丢失重传；这次返回成功但不得续期。
    TEST_ASSERT_EQUAL_UINT32(880, TIM1->CCR2);
    tick(1);
    assert_coasting();
    TEST_ASSERT_FALSE(motor_test_keep(73, 0));
    TEST_ASSERT_FALSE(motor_test_keep(73, 1));
    TEST_ASSERT_TRUE(motor_test_wheels(74, 100, 120, 5000));
    TEST_ASSERT_TRUE(motor_test_keep(74, 40000u)); // 新动作从首个心跳重新开始序号判定。
    TEST_ASSERT_FALSE(motor_test_keep(73, 2));
}

/** @brief 在动作总时长 65535 ms 边界持续正确续期，验证心跳不能改变总时限。 */
static void test_absolute_deadline(void)
{
    TEST_ASSERT_TRUE(motor_test_wheels(0, -300, 0, UINT16_MAX)); // 只让左履带向后，序号 0 也有效。
    TEST_ASSERT_EQUAL_UINT32(0, TIM1->CCR1 | TIM1->CCR2);
    TEST_ASSERT_EQUAL_UINT32(1000, TIM1->CCR3);
    TEST_ASSERT_EQUAL_UINT32(700, TIM1->CCR4);
    // 163 段 × 400 ms = 65200 ms，尚差 335 ms 到总截止时刻。
    for (unsigned i = 0; i < 163u; i++)
    {
        tick(400);
        TEST_ASSERT_TRUE(motor_test_keep(0, (uint16_t)(i + 1u)));
    }
    tick(334);
    TEST_ASSERT_TRUE(motor_test_keep(0, 164));
    TEST_ASSERT_EQUAL_UINT32(700, TIM1->CCR4);
    tick(1);
    assert_coasting();
    TEST_ASSERT_FALSE(motor_test_keep(0, 1));
}

/** @brief 越界及零时长非零轮组被拒绝，绝不刷新正在输出的倒计时。 */
static void test_invalid_input_keeps_existing_deadline(void)
{
    TEST_ASSERT_TRUE(motor_test_wheels(7, 0, -300, 1));
    TEST_ASSERT_EQUAL_UINT32(700, TIM1->CCR1); // 右履带向后，左履带滑行。
    TEST_ASSERT_EQUAL_UINT32(1000, TIM1->CCR2);
    TEST_ASSERT_EQUAL_UINT32(0, TIM1->CCR3 | TIM1->CCR4);
    TEST_ASSERT_FALSE(motor_test_wheels(8, -301, 0, 100));
    TEST_ASSERT_FALSE(motor_test_wheels(8, 0, 301, 100));
    TEST_ASSERT_FALSE(motor_test_wheels(8, 0, -1, 0));
    TEST_ASSERT_FALSE(motor_test_wheels(8, 0, 0, 1));
    TEST_ASSERT_FALSE(motor_test_keep(8, 1));
    TEST_ASSERT_EQUAL_UINT32(700, TIM1->CCR1);
    tick(1);
    assert_coasting();
}

/** @brief 新动作接替旧动作、显式停止及重新初始化均使旧心跳失效。 */
static void test_stop_and_restart(void)
{
    TEST_ASSERT_TRUE(motor_test_wheels(UINT16_MAX, 50, -60, 5000));
    TEST_ASSERT_TRUE(motor_test_wheels(0, -70, 80, 5000));
    TEST_ASSERT_FALSE(motor_test_keep(UINT16_MAX, 1)); // 无符号序号回绕后只认当前动作。
    TEST_ASSERT_TRUE(motor_test_keep(0, 1));
    TEST_ASSERT_EQUAL_UINT32(920, TIM1->CCR2);
    TEST_ASSERT_EQUAL_UINT32(930, TIM1->CCR4);
    TEST_ASSERT_TRUE(motor_test_wheels(1, 0, 0, 0)); // 显式停车可使用独立命令序号。
    assert_coasting();
    TEST_ASSERT_FALSE(motor_test_keep(0, 1));
    TEST_ASSERT_TRUE(motor_test_wheels(2, 100, 100, 5000)); // 新动作能够从停止状态重新启动。
    motor_init(); // 上电初始化第一步应撤去残留输出及心跳。
    assert_coasting();
    TEST_ASSERT_FALSE(motor_test_keep(2, 1));
}

/** @brief 单轮有线接管撤销双轮无线动作，保留有线控制自身的期限。 */
static void test_cli_override(void)
{
    TEST_ASSERT_TRUE(motor_test_wheels(18, 150, 150, 5000));
    TEST_ASSERT_TRUE(motor_set_timed(MOTOR_A, -200, 800));
    TEST_ASSERT_FALSE(motor_test_keep(18, 1));
    TEST_ASSERT_EQUAL_UINT32(0, TIM1->CCR3 | TIM1->CCR4); // 未接管的一侧立即滑行。
    tick(799);
    TEST_ASSERT_EQUAL_UINT32(800, TIM1->CCR1);
    TEST_ASSERT_EQUAL_UINT32(1000, TIM1->CCR2);
    tick(1);
    assert_coasting();
}

/** @brief 自主控制接管后其输出持续到下一命令，不受旧心跳及原动作截止时间影响。 */
static void test_autonomous_override(void)
{
    TEST_ASSERT_TRUE(motor_test_wheels(19, 120, 120, 200));
    motor_set(MOTOR_B, 220);
    TEST_ASSERT_FALSE(motor_test_keep(19, 1));
    tick(800);
    TEST_ASSERT_EQUAL_UINT32(0, TIM1->CCR1 | TIM1->CCR2);
    TEST_ASSERT_EQUAL_UINT32(1000, TIM1->CCR3);
    TEST_ASSERT_EQUAL_UINT32(780, TIM1->CCR4);
    motor_stop_all();
    assert_coasting();
}

/** @brief 比赛锁关闭时取消活动动作，迟到 START/KEEP/STOP 都不得干预自主输出。 */
static void test_match_lock(void)
{
    TEST_ASSERT_TRUE(motor_test_wheels(20, -200, -200, 3000));
    motor_lock_manual();
    assert_coasting();
    motor_set(MOTOR_A, 75); // 模拟随后自主策略取得的电机输出。
    TEST_ASSERT_FALSE(motor_test_keep(20, 1));
    TEST_ASSERT_FALSE(motor_test_wheels(21, 0, 0, 0));
    TEST_ASSERT_FALSE(motor_test_wheels(22, 300, 300, 100));
    tick(3000);
    TEST_ASSERT_EQUAL_UINT32(1000, TIM1->CCR1);
    TEST_ASSERT_EQUAL_UINT32(925, TIM1->CCR2);
    TEST_ASSERT_EQUAL_UINT32(0, TIM1->CCR3 | TIM1->CCR4);
}

/** @brief 主机测试入口；返回失败用例数。 */
int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_link_loss);
    RUN_TEST(test_heartbeat_sequence);
    RUN_TEST(test_absolute_deadline);
    RUN_TEST(test_invalid_input_keeps_existing_deadline);
    RUN_TEST(test_stop_and_restart);
    RUN_TEST(test_cli_override);
    RUN_TEST(test_autonomous_override);
    RUN_TEST(test_match_lock); // 生产比赛锁只能由复位清除，锁定测试排在最后。
    return UNITY_END();
}
