/** @file test_route_control.c
 * @brief 以 T7 2026-11-18 两种原地转向的实测符号校验直行纠偏，单位见 route_control.h。
 */
#include "route_control.h"
#include "unity.h"
#include <stdio.h>

/** @brief 每例独立，无共享状态。 */
void setUp(void) {}
/** @brief 纯计算，无清理操作。 */
void tearDown(void) {}

/** @brief 无论基础速度方向如何，增大 HWT 原始航向均要求左轮指令大于右轮。 */
static void test_heading_sign(void)
{
    int16_t left, right;
    route_control_straight(150, 1000, 0, 0, &left, &right);
    TEST_ASSERT_TRUE(left > right && right > 0);
    route_control_straight(-150, 1000, 0, 0, &left, &right);
    TEST_ASSERT_TRUE(left > right && left < 0);
    route_control_straight(150, -300, 0, 0, &left, &right);
    TEST_ASSERT_TRUE(left < right);
}

/** @brief 跨 ±180° 时两侧仅有小修正；同一物理航向的两个表示应零修正。 */
static void test_wrap(void)
{
    int16_t left, right;
    route_control_straight(150, -17900, 17900, 0, &left, &right);
    TEST_ASSERT_EQUAL_INT16(143, left); // 正向最短差为 2°，含历史 −15‰ 配平。
    TEST_ASSERT_EQUAL_INT16(150, right);
    route_control_straight(150, 17900, -17900, 0, &left, &right);
    TEST_ASSERT_EQUAL_INT16(127, left);
    TEST_ASSERT_EQUAL_INT16(150, right);
    route_control_straight(-200, -18000, 18000, 0, &left, &right);
    TEST_ASSERT_EQUAL_INT16(-185, left);
    TEST_ASSERT_EQUAL_INT16(-200, right);
}

/** @brief 阻尼抵消现有转速；饱和边界测试覆盖最大角速度及输入整数极值。 */
static void test_damping_and_limits(void)
{
    int16_t left, right;
    route_control_straight(800, 0, 0, 10000, &left, &right);
    TEST_ASSERT_EQUAL_INT16(775, left);
    TEST_ASSERT_EQUAL_INT16(800, right);
    route_control_straight(-800, 0, 0, -10000, &left, &right);
    TEST_ASSERT_EQUAL_INT16(-775, left);
    TEST_ASSERT_EQUAL_INT16(-800, right);
    route_control_straight(INT16_MAX, INT16_MIN, INT16_MAX, INT32_MIN, &left, &right);
    TEST_ASSERT_EQUAL_INT16(800, left);
    TEST_ASSERT_EQUAL_INT16(620, right);
    route_control_straight(INT16_MIN, INT16_MAX, INT16_MIN, INT32_MAX, &left, &right);
    TEST_ASSERT_EQUAL_INT16(-800, left);
    TEST_ASSERT_EQUAL_INT16(-620, right);
    route_control_straight(0, 10000, -10000, INT32_MAX, &left, &right);
    TEST_ASSERT_EQUAL_INT16(0, left);
    TEST_ASSERT_EQUAL_INT16(0, right);
}

/** @brief 以 11/18 原脚本单侧降速为独立基线：准确跟踪三条斜坡时阻尼为零。 */
static void test_three_logged_ramps(void)
{
    int16_t left, right;
    route_control_heading(300, 1000, 1000, 16250, 16250, &left, &right); // 右 65° / 4 s。
    TEST_ASSERT_EQUAL_INT16(300, left);
    TEST_ASSERT_EQUAL_INT16(206, right);
    route_control_heading(800, 2000, 2000, -10000, -10000, &left, &right); // 左 35° / 3.5 s。
    TEST_ASSERT_EQUAL_INT16(718, left);
    TEST_ASSERT_EQUAL_INT16(800, right);
    route_control_heading(-800, -1000, -1000, 16667, 16667, &left, &right); // 右 75° / 4.5 s。
    TEST_ASSERT_EQUAL_INT16(-673, left); // 倒车固定配平 +15‰；右转角速度前馈仍为正。
    TEST_ASSERT_EQUAL_INT16(-800, right);
}

/** @brief 极端目标角速度仍守住 800‰；超前且角速度过高时能给反向修正。 */
static void test_rate_feedback(void)
{
    int16_t left, right;
    route_control_heading(800, 0, 0, INT32_MAX, INT32_MIN, &left, &right);
    TEST_ASSERT_EQUAL_INT16(800, left);
    TEST_ASSERT_EQUAL_INT16(620, right);
    route_control_heading(800, 0, 0, INT32_MIN, INT32_MAX, &left, &right);
    TEST_ASSERT_EQUAL_INT16(620, left);
    TEST_ASSERT_EQUAL_INT16(800, right);
    route_control_heading(300, 0, 1500, 10000, 30000, &left, &right);
    TEST_ASSERT_EQUAL_INT16(272, left); // −15+67−60−20 = −28‰。
    TEST_ASSERT_EQUAL_INT16(300, right);
}

/** @brief 按 10 ms 采样右转斜坡，跨过 +180° 时保持跟踪；落后 5° 需追加 20‰ 轮差。 */
static void test_tracking_across_wrap(void)
{
    for (int tick = 0; tick <= 400; ++tick)
    {
        int32_t planned = 17000 + 6500 * tick / 400; // 独立时间线：170° 起，4 s 右转 65°。
        int32_t actual = planned - 500; // 模拟保持恒定的 5° 跟踪误差。
        int16_t target = (int16_t)(planned > 18000 ? planned - 36000 : planned);
        int16_t yaw = (int16_t)(actual > 18000 ? actual - 36000 : actual);
        int16_t left, right;
        route_control_heading(800, target, yaw, 16250, 16250, &left, &right);
        TEST_ASSERT_EQUAL_INT16(800, left);
        TEST_ASSERT_EQUAL_INT16(686, right);
    }
}

/** @brief 运行确定性差速底盘对照，返回第 5 秒实测减目标的航向偏差（°，右正）。
 * @param base 物理基础轮指令，取 +800 或 −800‰。
 * @param mode 0 等占空比开环，1 历史无积分控制，2 本轮有界积分控制。
 * @param rate_mdps 目标角速度，测试取 0 或 ±16250（0.001°/s）。
 * @note 只在主机测试调用。假设左轮满占空比 0.60 m/s、右轮有效速度低 4%、
 *       轮距 0.22 m，两侧相同一阶时常 0.15 s。初始静止、航向为零，无噪声、无随机数。
 */
static double simulate_unequal_tracks(int16_t base, int mode, int32_t rate_mdps)
{
    const double dt = 0.010, tau = 0.15, track_m = 0.22;
    const double left_mps = 0.60, right_mps = 0.96 * left_mps;
    const double degrees_per_rad = 57.29577951308232;
    double yaw_deg = 0.0, wz_dps = 0.0;
    route_heading_state_t state = {0};
    for (int tick = 0; tick < 500; ++tick)
    {
        int16_t left = base, right = base;
        if (mode != 0)
        {
            // 量化到 HWT 输出单位；仿真轨迹保持在 ±180° 内，输入可用 int16_t 表示。
            int16_t yaw_cdeg = (int16_t)(yaw_deg * 100.0 + (yaw_deg < 0 ? -0.5 : 0.5));
            int32_t wz_mdps = (int32_t)(wz_dps * 1000.0 + (wz_dps < 0 ? -0.5 : 0.5));
            int16_t target = (int16_t)(tick * rate_mdps / 1000); // 10 ms 一拍，目标单位为厘度。
            if (mode == 2)
                route_control_heading_step(&state, base, target, yaw_cdeg, rate_mdps, wz_mdps, 10, &left, &right);
            else
                route_control_heading(base, target, yaw_cdeg, rate_mdps, wz_mdps, &left, &right);
        }
        // 原始角速度右转为正；轮速差除以轮距得到弧度每秒，再换成度每秒。
        double steady_wz = (left * left_mps - right * right_mps) / (1000.0 * track_m) * degrees_per_rad;
        wz_dps += (steady_wz - wz_dps) * dt / tau; // 两侧相同时常等价于对轮速差一阶滞后。
        yaw_deg += wz_dps * dt; // 以新角速度积分一拍。
    }
    return yaw_deg - 5.0 * rate_mdps / 1000.0;
}

/** @brief 对相同硬件轮差比较正反 80% 的开/闭环；检验倒车配平及同向纠偏。 */
static void test_imbalance_open_vs_closed(void)
{
    const double forward_open = simulate_unequal_tracks(800, 0, 0);
    const double forward_closed = simulate_unequal_tracks(800, 1, 0);
    const double reverse_open = simulate_unequal_tracks(-800, 0, 0);
    const double reverse_closed = simulate_unequal_tracks(-800, 1, 0);
    printf("simulation 5s yaw_deg: forward open=%+.3f closed=%+.3f; reverse open=%+.3f closed=%+.3f\n",
           forward_open, forward_closed, reverse_open, reverse_closed);
    // 相同的硬件速度差使倒车偏航反号；两种方向的终点绝对偏航都应低于各自开环的一半。
    TEST_ASSERT_TRUE(forward_open > 0 && reverse_open < 0);
    TEST_ASSERT_TRUE(forward_closed > -forward_open / 2 && forward_closed < forward_open / 2);
    TEST_ASSERT_TRUE(reverse_closed > reverse_open / 2 && reverse_closed < -reverse_open / 2);
    // 零角差、零角速时，仅固定轮差配平起效；拖慢的应是同一物理轮的速度幅值。
    int16_t left, right;
    route_control_heading(800, 0, 0, 0, 0, &left, &right);
    TEST_ASSERT_EQUAL_INT16(785, left);
    TEST_ASSERT_EQUAL_INT16(800, right);
    route_control_heading(-800, 0, 0, 0, 0, &left, &right);
    TEST_ASSERT_EQUAL_INT16(-785, left);
    TEST_ASSERT_EQUAL_INT16(-800, right);
}

/** @brief 回放第一条右弧约 6° 持续落后，同一条斜坡在 2 秒后应获得额外轮差。 */
static void test_sustained_arc_error(void)
{
    route_heading_state_t state = {0};
    int16_t left, right, old_left, old_right;
    for (int t = 0; t < 200; ++t)
    {
        int16_t target = (int16_t)(t * 1625 / 100); // 每拍 10 ms，16.25°/s。
        route_control_heading_step(&state, 800, target, target - 600, 16250, 16250, 10, &left, &right);
        route_control_heading(800, target, target - 600, 16250, 16250, &old_left, &old_right);
    }
    TEST_ASSERT_TRUE(left - right >= old_left - old_right + 20);
    TEST_ASSERT_TRUE(left <= 800 && right >= 620);
}

/** @brief 最短方向跨两侧回绕；已朝目标转动时应减力；停窗内先滑行再确认稳定。 */
static void test_pivot_wrap_damping_and_stop(void)
{
    int16_t left, right;
    TEST_ASSERT_FALSE(route_control_pivot(-17000, 17900, 0, 150, &left, &right));
    int16_t from_rest = left;
    TEST_ASSERT_TRUE(left > 0 && left == -right);
    TEST_ASSERT_FALSE(route_control_pivot(-17000, 17900, 15000, 150, &left, &right));
    TEST_ASSERT_TRUE(left >= 0 && left < from_rest && left == -right);
    TEST_ASSERT_FALSE(route_control_pivot(17000, -17900, 0, 50, &left, &right));
    TEST_ASSERT_EQUAL_INT16(-50, left);
    TEST_ASSERT_EQUAL_INT16(50, right);
    TEST_ASSERT_FALSE(route_control_pivot(-18000, 18000, INT32_MIN, 150, &left, &right));
    TEST_ASSERT_EQUAL_INT16(0, left);
    TEST_ASSERT_EQUAL_INT16(0, right);
    TEST_ASSERT_TRUE(route_control_pivot(17900, -17900, -4000, 150, &left, &right));
    TEST_ASSERT_EQUAL_INT16(0, left);
    TEST_ASSERT_EQUAL_INT16(0, right);
    TEST_ASSERT_FALSE(route_control_pivot(0, 18000, INT32_MAX, UINT16_MAX, &left, &right));
    TEST_ASSERT_EQUAL_INT16(-150, left);
    TEST_ASSERT_EQUAL_INT16(150, right);
    TEST_ASSERT_FALSE(route_control_pivot(9000, 0, INT32_MIN, 0, &left, &right));
    TEST_ASSERT_EQUAL_INT16(0, left);
    TEST_ASSERT_EQUAL_INT16(0, right);
}

/** @brief 同一失配和初始状态，对照前后退、直行及左右动态弧线的五秒终点偏差。 */
static void test_integral_plant_comparison(void)
{
    const int rates[] = {0, 16250, -16250};
    for (int base = -800; base <= 800; base += 1600)
    {
        for (unsigned i = 0; i < sizeof rates / sizeof rates[0]; ++i)
        {
            double pd = simulate_unequal_tracks(base, 1, rates[i]);
            double pi = simulate_unequal_tracks(base, 2, rates[i]);
            printf("5s base=%d rate_mdps=%d error_deg old=%+.3f integral=%+.3f\n", base, rates[i], pd, pi);
            TEST_ASSERT_TRUE(pi * pi < pd * pd);
        }
    }
}

/** @brief 饱和时不积累，开放余量时补偿有界；长间隔与停车均清除历史。 */
static void test_integral_limits_and_reset(void)
{
    route_heading_state_t state = {0};
    int16_t left, right;
    for (int t = 0; t < 100; ++t)
        route_control_heading_step(&state, -30, -17900, 17100, INT32_MAX, INT32_MIN, 100, &left, &right);
    route_control_heading_step(&state, -800, 0, 0, 0, 0, 0, &left, &right);
    TEST_ASSERT_EQUAL_INT16(15, left - right); // 前面一直饱和，本拍只有倒车配平。
    for (int t = 0; t < 100; ++t)
        route_control_heading_step(&state, 800, -17000, 18000, 0, 0, 100, &left, &right);
    TEST_ASSERT_EQUAL_INT16(75, left - right); // +10°：历史轮差 +25‰，积分最多 +50‰。
    route_control_heading_step(&state, 800, 0, 0, 0, 0, 101, &left, &right);
    TEST_ASSERT_EQUAL_INT16(-15, left - right);
    route_control_heading_step(&state, 800, 0, 1000, 0, 0, 100, &left, &right);
    route_control_heading_step(&state, 0, 0, 1000, 0, 0, 10, &left, &right);
    TEST_ASSERT_EQUAL_INT16(0, left);
    TEST_ASSERT_EQUAL_INT16(0, right);
    route_control_heading_step(&state, 800, 0, 0, 0, 0, 0, &left, &right);
    TEST_ASSERT_EQUAL_INT16(-15, left - right);
}

/** @brief 双向跨界转 40°，使用一阶滞后模型，验证两种方向均能进入并停留在到位窗。 */
static void test_pivot_settles_across_wrap(void)
{
    for (int sign = -1; sign <= 1; sign += 2)
    {
        double yaw = sign * 170.0, rate = 0;
        int16_t target = (int16_t)(sign * -15000);
        unsigned settled_ticks = 0;
        for (unsigned tick = 0; tick < 600; ++tick)
        {
            int16_t left, right;
            bool settled = route_control_pivot(target, (int16_t)(yaw * 100), (int32_t)(rate * 1000),
                                               150, &left, &right);
            TEST_ASSERT_EQUAL_INT16(-left, right);
            TEST_ASSERT_TRUE(left >= -150 && left <= 150);
            settled_ticks = settled ? settled_ticks + 1u : 0u;
            // 假设 150‰ 对转对应稳态 45°/s，时常 0.15 s，10 ms 采样，无噪声。
            rate += (0.15 * (left - right) - rate) * 0.010 / 0.15;
            yaw += rate * 0.010;
            if (yaw >= 180.0) yaw -= 360.0;
            if (yaw < -180.0) yaw += 360.0;
        }
        TEST_ASSERT_TRUE(settled_ticks >= 50u); // 最后至少 0.5 s 处于双轮滑行的到位窗。
        TEST_ASSERT_TRUE(yaw * 100 > target - 201 && yaw * 100 < target + 201);
    }
}

/** @brief Unity 主机测试入口。 */
int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_heading_sign);
    RUN_TEST(test_wrap);
    RUN_TEST(test_damping_and_limits);
    RUN_TEST(test_three_logged_ramps);
    RUN_TEST(test_rate_feedback);
    RUN_TEST(test_tracking_across_wrap);
    RUN_TEST(test_imbalance_open_vs_closed);
    RUN_TEST(test_sustained_arc_error);
    RUN_TEST(test_pivot_wrap_damping_and_stop);
    RUN_TEST(test_integral_plant_comparison);
    RUN_TEST(test_integral_limits_and_reset);
    RUN_TEST(test_pivot_settles_across_wrap);
    return UNITY_END();
}
