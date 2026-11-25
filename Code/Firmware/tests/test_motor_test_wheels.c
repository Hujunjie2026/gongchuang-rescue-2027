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
    TEST_ASSERT_TRUE(motor_test_wheels(7, 800, -800, 1));
    TEST_ASSERT_EQUAL_UINT32(200, TIM1->CCR1); // 右履带向后、左履带向前，均在 80% 边界。
    TEST_ASSERT_EQUAL_UINT32(1000, TIM1->CCR2);
    TEST_ASSERT_EQUAL_UINT32(200, TIM1->CCR3);
    TEST_ASSERT_EQUAL_UINT32(1000, TIM1->CCR4);
    TEST_ASSERT_FALSE(motor_test_wheels(8, -801, 0, 100));
    TEST_ASSERT_FALSE(motor_test_wheels(8, 0, 801, 100));
    TEST_ASSERT_FALSE(motor_test_wheels(8, 0, -1, 0));
    TEST_ASSERT_FALSE(motor_test_wheels(8, 0, 0, 1));
    TEST_ASSERT_FALSE(motor_test_keep(8, 1));
    TEST_ASSERT_EQUAL_UINT32(200, TIM1->CCR1);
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

/** @brief 原始 PWM 没有定时器；任一侧仍有输出时，领取都须保留原占空比。 */
static void test_claim_requires_both_raw_channels_idle(void)
{
    motor_set(MOTOR_A, 800);
    TEST_ASSERT_FALSE(motor_route_claim(motor_stop_generation()));
    TEST_ASSERT_EQUAL_UINT32(200, TIM1->CCR2);
    motor_set(MOTOR_B, -400);
    motor_set(MOTOR_A, 0);
    TEST_ASSERT_FALSE(motor_route_claim(motor_stop_generation()));
    TEST_ASSERT_EQUAL_UINT32(600, TIM1->CCR3);
    TEST_ASSERT_EQUAL_UINT32(1000, TIM1->CCR4);
    TEST_ASSERT_FALSE(motor_route_owned());
    motor_set(MOTOR_B, 0);
    TEST_ASSERT_TRUE(motor_route_claim(motor_stop_generation()));
}

/** @brief 领取失败不取消单轮期限，也不续期或破坏无线动作的有效心跳。 */
static void test_claim_preserves_manual_deadlines(void)
{
    TEST_ASSERT_TRUE(motor_set_timed(MOTOR_B, 600, 2));
    tick(1);
    TEST_ASSERT_FALSE(motor_route_claim(motor_stop_generation()));
    TEST_ASSERT_EQUAL_UINT32(400, TIM1->CCR4);
    tick(1);
    assert_coasting();
    TEST_ASSERT_TRUE(motor_set_timed(MOTOR_A, 0, 1));
    TEST_ASSERT_FALSE(motor_route_claim(motor_stop_generation())); // 定时命令仍在占用通道，即使占空比为零。
    tick(1);
    TEST_ASSERT_TRUE(motor_test_wheels(23, 300, 400, 2000));
    tick(400);
    TEST_ASSERT_FALSE(motor_route_claim(motor_stop_generation()));
    TEST_ASSERT_TRUE(motor_test_keep(23, 1));
    tick(499);
    TEST_ASSERT_FALSE(motor_route_claim(motor_stop_generation()));
    TEST_ASSERT_EQUAL_UINT32(600, TIM1->CCR2);
    tick(1);
    assert_coasting();
    TEST_ASSERT_TRUE(motor_route_claim(motor_stop_generation()));
}

/** @brief 空载预检跨越多次租期仍独占；停车后旧一轮无法通过换段或刷新恢复。 */
static void test_pending_route_stays_idle_until_global_stop(void)
{
    TEST_ASSERT_TRUE(motor_route_claim(motor_stop_generation()));
    tick(1500);
    TEST_ASSERT_TRUE(motor_route_owned());
    TEST_ASSERT_FALSE(motor_set_timed(MOTOR_A, 100, 20));
    TEST_ASSERT_FALSE(motor_test_wheels(3, 100, 100, 20));
    motor_set(MOTOR_B, -800);
    assert_coasting();
    motor_stop_all();
    TEST_ASSERT_FALSE(motor_route_owned());
    TEST_ASSERT_FALSE(motor_route_begin_segment(100));
    TEST_ASSERT_FALSE(motor_route_apply(100, 100, 80));
    assert_coasting();
}

/** @brief 连续本地刷新可跨越无线心跳期限，但不能延长由 TIM6 锁定的段期限。 */
static void test_route_deadline(void)
{
    TEST_ASSERT_TRUE(motor_route_claim(motor_stop_generation()));
    TEST_ASSERT_TRUE(motor_route_owned());
    assert_coasting();
    TEST_ASSERT_FALSE(motor_test_keep(23, 1));
    TEST_ASSERT_FALSE(motor_route_claim(motor_stop_generation()));
    TEST_ASSERT_TRUE(motor_route_begin_segment(601));
    for (unsigned elapsed = 0; elapsed < 600; elapsed += 10)
    {
        TEST_ASSERT_TRUE(motor_route_apply(-800, 800, 30));
        tick(10);
    }
    TEST_ASSERT_EQUAL_UINT32(200, TIM1->CCR2);
    TEST_ASSERT_EQUAL_UINT32(200, TIM1->CCR4);
    tick(1);
    assert_coasting();
    TEST_ASSERT_TRUE(motor_route_owned()); // 正常段末等下一拍，不伪报为失联。
    TEST_ASSERT_FALSE(motor_route_apply(50, 50, 30));
    // 正常段末先停；下一控制拍可显式开下一段，无需重新领取。
    tick(10);
    TEST_ASSERT_TRUE(motor_route_begin_segment(100));
    TEST_ASSERT_TRUE(motor_route_apply(50, 50, 15));
    tick(15);
    assert_coasting();
    TEST_ASSERT_FALSE(motor_route_owned());
    TEST_ASSERT_FALSE(motor_route_begin_segment(100)); // 刷新超时已撤销整趟。
}

/** @brief 领取到显式释放期间屏蔽其他写者；全局停车和无线零轮组可随时取消。 */
static void test_route_cancel_and_ownership(void)
{
    for (unsigned cancel = 0; cancel < 3u; ++cancel)
    {
        TEST_ASSERT_TRUE(motor_route_claim(motor_stop_generation()));
        TEST_ASSERT_TRUE(motor_route_apply(INT16_MIN, INT16_MAX, 500));
        motor_set(MOTOR_B, -100);
        TEST_ASSERT_FALSE(motor_set_timed(MOTOR_A, -100, 5));
        TEST_ASSERT_FALSE(motor_test_wheels(4, 200, 100, 5));
        TEST_ASSERT_FALSE(motor_test_keep(4, 1));
        TEST_ASSERT_EQUAL_UINT32(200, TIM1->CCR2); // 饱和至右 +800‰。
        TEST_ASSERT_EQUAL_UINT32(200, TIM1->CCR4); // 左 −800‰ 对应 B 原始正向。
        if (cancel == 0)
            motor_stop_all(); // CLI stop、Error_Handler、HardFault 的共同入口。
        else if (cancel == 1)
            TEST_ASSERT_TRUE(motor_test_wheels(5, 0, 0, 0));
        else
            motor_route_release();
        tick(1);
        assert_coasting();
        TEST_ASSERT_FALSE(motor_route_owned());
        TEST_ASSERT_FALSE(motor_route_apply(100, 100, 80));
        TEST_ASSERT_FALSE(motor_route_begin_segment(500));
    }
    TEST_ASSERT_TRUE(motor_set_timed(MOTOR_A, -800, 2));
    motor_route_release(); // 迟到的清理不得覆盖下一位所有者。
    TEST_ASSERT_FALSE(motor_set_timed(MOTOR_A, 801, 1));
    TEST_ASSERT_FALSE(motor_set_timed(MOTOR_A, -801, 1));
    TEST_ASSERT_EQUAL_UINT32(200, TIM1->CCR1);
    TEST_ASSERT_TRUE(motor_set_timed(MOTOR_A, 800, 1));
    tick(1);
    assert_coasting();
}

/** @brief 短刷新上限、空段、非法时限及段间超时都不能留下可唤醒的旧动作。 */
static void test_route_expiry_edges(void)
{
    TEST_ASSERT_TRUE(motor_route_claim(motor_stop_generation()));
    TEST_ASSERT_TRUE(motor_route_apply(50, 100, UINT16_MAX));
    tick(MOTOR_ROUTE_REFRESH_MAX_MS - 1u);
    TEST_ASSERT_EQUAL_UINT32(900, TIM1->CCR2);
    tick(1);
    assert_coasting();
    TEST_ASSERT_FALSE(motor_route_apply(50, 100, 80));
    TEST_ASSERT_TRUE(motor_route_claim(motor_stop_generation()));
    TEST_ASSERT_TRUE(motor_route_begin_segment(1));
    TEST_ASSERT_TRUE(motor_route_apply(0, 0, 80)); // 路线中的静置段也有双重期限。
    tick(1);
    TEST_ASSERT_FALSE(motor_route_apply(20, 20, 80));
    tick(79);
    TEST_ASSERT_FALSE(motor_route_begin_segment(100));
    TEST_ASSERT_TRUE(motor_route_claim(motor_stop_generation()));
    TEST_ASSERT_TRUE(motor_route_apply(50, 100, 80));
    TEST_ASSERT_FALSE(motor_route_apply(50, 100, 0));
    assert_coasting();
    TEST_ASSERT_FALSE(motor_route_apply(50, 100, 80));
    TEST_ASSERT_TRUE(motor_route_claim(motor_stop_generation()));
    TEST_ASSERT_FALSE(motor_route_begin_segment(0));
    TEST_ASSERT_FALSE(motor_route_apply(50, 100, 80));
}

/** @brief 空闲时入队的 START 在无线零停车后也过期；新的 START 可在调用方临界区内领取。 */
static void test_stop_generation_for_queued_start(void)
{
    uint32_t queued = motor_stop_generation();
    TEST_ASSERT_FALSE(motor_test_wheels(1, 0, 0, 1));
    TEST_ASSERT_EQUAL_UINT32(queued, motor_stop_generation());
    TEST_ASSERT_TRUE(motor_test_wheels(2, 0, 0, 0));
    TEST_ASSERT_EQUAL_UINT32(queued + 1u, motor_stop_generation());

    motor_test_primask = 1u; // 模拟 START 处理的外层关中断区。
    bool stale_granted = motor_route_claim(queued);
    uint32_t fresh = motor_stop_generation();
    bool fresh_granted = motor_route_claim(fresh);
    uint32_t mask_after_claim = motor_test_primask;
    motor_test_primask = 0u;
    TEST_ASSERT_FALSE(stale_granted);
    TEST_ASSERT_TRUE(fresh_granted);
    TEST_ASSERT_EQUAL_UINT32(1u, mask_after_claim);
    TEST_ASSERT_EQUAL_UINT32(fresh, motor_stop_generation());
    TEST_ASSERT_TRUE(motor_test_wheels(3, 0, 0, 0)); // 已领未输出也可撤销。
    TEST_ASSERT_FALSE(motor_route_owned());
    TEST_ASSERT_FALSE(motor_route_apply(10, 10, 80));
    motor_stop_all(); // 已经滑行仍须再失效一代。
    TEST_ASSERT_EQUAL_UINT32(fresh + 2u, motor_stop_generation());
    assert_coasting();
}

/** @brief 有线零命令撤销无线双轮才计全局停车；单轮滑行、TIM6 失效和普通释放不计。 */
static void test_stop_generation_for_single_wheel_override(void)
{
    uint32_t generation = motor_stop_generation();
    TEST_ASSERT_TRUE(motor_test_wheels(1, 400, 500, 50));
    TEST_ASSERT_TRUE(motor_set_timed(MOTOR_A, 0, 10));
    assert_coasting();
    TEST_ASSERT_FALSE(motor_test_keep(1, 1));
    TEST_ASSERT_EQUAL_UINT32(generation + 1u, motor_stop_generation());
    tick(10);
    TEST_ASSERT_TRUE(motor_test_wheels(2, 400, 500, 50));
    motor_set(MOTOR_B, 0);
    assert_coasting();
    TEST_ASSERT_EQUAL_UINT32(generation + 2u, motor_stop_generation());
    motor_set(MOTOR_B, 300);
    TEST_ASSERT_TRUE(motor_set_timed(MOTOR_A, 0, 1));
    TEST_ASSERT_EQUAL_UINT32(700, TIM1->CCR4);
    motor_set(MOTOR_B, 0);
    tick(1);
    TEST_ASSERT_TRUE(motor_route_claim(motor_stop_generation()));
    motor_route_release();
    TEST_ASSERT_TRUE(motor_route_claim(motor_stop_generation()));
    TEST_ASSERT_TRUE(motor_route_apply(20, 20, 1));
    tick(1);
    TEST_ASSERT_FALSE(motor_route_owned());
    TEST_ASSERT_EQUAL_UINT32(generation + 2u, motor_stop_generation());
}

/** @brief 真实驱动验证同一轮第一次撤驱动者获胜；松开 KEY1 和重复收尾均保留结果。 */
static void test_route_end_first_owner(void)
{
    TEST_ASSERT_TRUE(motor_route_claim(motor_stop_generation()));
    TEST_ASSERT_TRUE(motor_route_apply(100,100,50));
    motor_route_stop_hold(true);
    motor_route_stop_hold(false);
    TEST_ASSERT_EQUAL(MOTOR_ROUTE_STOPPED,motor_route_release());
    assert_coasting();

    TEST_ASSERT_TRUE(motor_route_claim(motor_stop_generation()));
    TEST_ASSERT_EQUAL(MOTOR_ROUTE_RELEASED,motor_route_release());
    motor_route_stop_hold(true);
    TEST_ASSERT_EQUAL(MOTOR_ROUTE_RELEASED,motor_route_release());
    motor_route_stop_hold(false);

    TEST_ASSERT_TRUE(motor_route_claim(motor_stop_generation()));
    TEST_ASSERT_TRUE(motor_route_apply(100,100,1));
    tick(1);
    motor_route_stop_hold(true);
    motor_route_stop_hold(false);
    TEST_ASSERT_EQUAL(MOTOR_ROUTE_LOST,motor_route_release());
    assert_coasting();
}

/** @brief 实体启动锁住人工入口，保留已经认领的自主路线及其原始截止时间。 */
static void test_match_lock(void)
{
    uint32_t queued = motor_stop_generation();
    TEST_ASSERT_TRUE(motor_route_claim(motor_stop_generation()));
    TEST_ASSERT_TRUE(motor_route_apply(100, 100, 50));
    tick(20);
    motor_lock_manual();
    TEST_ASSERT_TRUE(motor_route_owned());
    tick(30);
    assert_coasting();
    TEST_ASSERT_FALSE(motor_route_owned());
    motor_set(MOTOR_A, 75);
    assert_coasting();
    TEST_ASSERT_FALSE(motor_set_timed(MOTOR_A, 75, 100));
    TEST_ASSERT_FALSE(motor_test_keep(20, 1));
    TEST_ASSERT_FALSE(motor_test_wheels(21, 0, 0, 0));
    TEST_ASSERT_FALSE(motor_test_wheels(22, 300, 300, 100));
    TEST_ASSERT_FALSE(motor_route_claim(queued)); // 首次锁存前的待办不可越过锁存。
    TEST_ASSERT_TRUE(motor_route_claim(motor_stop_generation()));
    TEST_ASSERT_TRUE(motor_route_apply(75, 75, 50));
    motor_route_stop_hold(true);
    assert_coasting();
    uint32_t during_stop = motor_stop_generation();
    TEST_ASSERT_FALSE(motor_route_apply(75, 75, 50));
    TEST_ASSERT_FALSE(motor_route_claim(during_stop));
    motor_route_stop_hold(false);
    TEST_ASSERT_FALSE(motor_route_claim(during_stop)); // 按住时排队的请求松开后仍然过期。
    TEST_ASSERT_TRUE(motor_route_claim(motor_stop_generation()));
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
    RUN_TEST(test_claim_requires_both_raw_channels_idle);
    RUN_TEST(test_claim_preserves_manual_deadlines);
    RUN_TEST(test_pending_route_stays_idle_until_global_stop);
    RUN_TEST(test_route_deadline);
    RUN_TEST(test_route_cancel_and_ownership);
    RUN_TEST(test_route_expiry_edges);
    RUN_TEST(test_stop_generation_for_queued_start);
    RUN_TEST(test_stop_generation_for_single_wheel_override);
    RUN_TEST(test_route_end_first_owner);
    RUN_TEST(test_match_lock); // 生产比赛锁只能由复位清除，锁定测试排在最后。
    return UNITY_END();
}
