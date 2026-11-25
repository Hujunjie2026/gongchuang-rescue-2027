/**
 * @file test_odometry.c
 * @brief odometry（航迹推算）与 gyro_heading（陀螺航向 + 零偏学习）的电脑端单元测试。
 *
 * seam：编码器计数增量、陀螺角速度、静止标志作为输入，位姿作为输出（AI 自定，见提交说明）。
 * 期望值手算：轮径 0.065 m、每转 64000 计数 → 每计数 π × 0.065 / 64000 ≈ 3.1907e-6 m。
 */
#include "unity.h"
#include "gyro_heading.h"
#include "odometry.h"

#include <math.h>

#define PI_F 3.14159265f

/** @brief Unity 在每个测试前调用。 */
void setUp(void)
{
}

/** @brief Unity 在每个测试后调用。 */
void tearDown(void)
{
}

/** 测试用几何：轮径 65 mm、轮距 150 mm、64000 计数/转 */
static const odom_cfg_t CFG = {0.065f, 0.150f, 64000.0f};

/** @brief 每计数的弧长（m）。 @return π·D / CPR */
static float m_per_count(void)
{
    return PI_F * CFG.wheel_diam_m / CFG.counts_per_rev;
}

/** @brief 来源优先级：HWT101 > IMU > 编码器。 */
static void test_pick_source(void)
{
    TEST_ASSERT_EQUAL_INT(HEADING_SRC_HWT101, odom_pick_source(true, true));
    TEST_ASSERT_EQUAL_INT(HEADING_SRC_HWT101, odom_pick_source(true, false));
    TEST_ASSERT_EQUAL_INT(HEADING_SRC_IMU, odom_pick_source(false, true));
    TEST_ASSERT_EQUAL_INT(HEADING_SRC_ENCODER, odom_pick_source(false, false));
}

/** @brief 直行 1 m（每步两轮各 100 计数）：x ≈ 1 m，y、θ 不变；累计距离 1 m。 */
static void test_straight_line(void)
{
    odom_t o;
    odom_init(&o, &CFG, (pose_t){0, 0, 0});
    int steps = (int)(1.0f / (100.0f * m_per_count()));
    for (int i = 0; i < steps; i++)
    {
        odom_step(&o, 100, 100, HEADING_SRC_ENCODER, 0.0f);
    }
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 1.0f, o.pose.x_m);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, o.pose.y_m);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, o.pose.theta_rad);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 1.0f, o.dist_m);
}

/** @brief 编码器差速原地转：右轮前进 L、左轮后退 L → θ = 2L / 轮距；转 90° 后位置不动。 */
static void test_spin_in_place_encoder(void)
{
    odom_t o;
    odom_init(&o, &CFG, (pose_t){0, 0, 0});
    // 90° 需要每轮走 (π/2) × 轮距 / 2 的弧长
    float arc = 0.5f * PI_F * CFG.track_m * 0.5f;
    int counts = (int)lroundf(arc / m_per_count());
    for (int i = 0; i < 100; i++)
    {
        odom_step(&o, -counts / 100, counts / 100, HEADING_SRC_ENCODER, 0.0f);
    }
    TEST_ASSERT_FLOAT_WITHIN(0.01f, PI_F / 2.0f, o.pose.theta_rad);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, o.pose.x_m);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, o.pose.y_m);
}

/**
 * @brief 外部陀螺航向优先于差速：画一个半径 0.5 m 的四分之一圆（每步弧长 ds、陀螺 dθ = ds / R），
 *        终点应在 (R, R)，θ = 90°；故意给两轮相同计数（差速说没转），证明用的是陀螺。
 */
static void test_quarter_circle_with_gyro(void)
{
    const float R = 0.5f;
    odom_t o;
    odom_init(&o, &CFG, (pose_t){0, 0, 0});
    int per = 50;
    float ds = (float)per * m_per_count();
    int steps = (int)lroundf((PI_F / 2.0f * R) / ds);
    for (int i = 0; i < steps; i++)
    {
        odom_step(&o, per, per, HEADING_SRC_IMU, ds / R);
    }
    TEST_ASSERT_FLOAT_WITHIN(0.005f, R, o.pose.x_m);
    TEST_ASSERT_FLOAT_WITHIN(0.005f, R, o.pose.y_m);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, PI_F / 2.0f, o.pose.theta_rad);
    TEST_ASSERT_EQUAL_INT(HEADING_SRC_IMU, o.src);
}

/** @brief 角度折回：3π/2 → −π/2，−π → π（区间 (−π, π]）。 */
static void test_wrap(void)
{
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, -PI_F / 2.0f, odom_wrap_pi(1.5f * PI_F));
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, PI_F, odom_wrap_pi(-PI_F));
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.1f, odom_wrap_pi(0.1f + 4.0f * PI_F));
}

/**
 * @brief 陀螺零偏学习：静止 5 s（零偏 0.01 rad/s）后零偏估计收敛到 1% 以内且返回 0；
 *        之后运动 1 s、真实角速度 0.5 rad/s，积分航向 ≈ 0.5 rad（零偏已扣掉）。
 */
static void test_gyro_bias_learning(void)
{
    gyro_heading_t g;
    gyro_heading_init(&g, 1.0f);
    const float bias = 0.01f;
    const float dt = 0.01f;
    for (int i = 0; i < 500; i++)
    {
        TEST_ASSERT_EQUAL_FLOAT(0.0f, gyro_heading_step(&g, bias, dt, true));
    }
    TEST_ASSERT_TRUE(g.learned);
    TEST_ASSERT_FLOAT_WITHIN(bias * 0.1f, bias, g.bias_rad_s);
    float th = 0.0f;
    for (int i = 0; i < 100; i++)
    {
        th += gyro_heading_step(&g, 0.5f + bias, dt, false);
    }
    TEST_ASSERT_FLOAT_WITHIN(0.005f, 0.5f, th);
}

/** @brief 安装方向 −1（Z 轴朝下）：读数为正时航向减小。 */
static void test_gyro_sign(void)
{
    gyro_heading_t g;
    gyro_heading_init(&g, -1.0f);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, -0.01f, gyro_heading_step(&g, 1.0f, 0.01f, false));
}

/** @brief 测试入口。 @return Unity 失败计数 */
int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_pick_source);
    RUN_TEST(test_straight_line);
    RUN_TEST(test_spin_in_place_encoder);
    RUN_TEST(test_quarter_circle_with_gyro);
    RUN_TEST(test_wrap);
    RUN_TEST(test_gyro_bias_learning);
    RUN_TEST(test_gyro_sign);
    return UNITY_END();
}
