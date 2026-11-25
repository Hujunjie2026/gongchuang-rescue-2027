/**
 * @file test_motion_sim.c
 * @brief 运动层（control/motion）的梯形规划单元测试 + 差速底盘闭环仿真（tests/sim_chassis）。
 *
 * 闭环：仿真器（电机 + 编码器 + 速度环 1 kHz）→ 编码器增量 + 陀螺航向增量 → odometry → motion（100 Hz）→ 两轮目标。
 * 陀螺用仿真的真实航向增量（HWT101 / BMI323 零偏已扣的理想情况）；另有一组只用编码器航向的对照。
 * 判定（用户 J 项，指标 AI 自定，见提交说明）：直线 1 m 终点误差 ≤ 1 cm、航向 ≤ 1°；原地转 90° / 180° 误差 ≤ 1°；
 * 到点 (0.8, 0.6) 误差 ≤ 2 cm；全部在超时之前完成；梯形速度不超过上限。
 */
#include "unity.h"
#include "motion.h"
#include "odometry.h"
#include "sim_chassis.h"

#include <math.h>
#include <stdio.h>

#define PI_F 3.14159265f
#define DEG(x) ((x) * PI_F / 180.0f)

/** @brief Unity 在每个测试前调用。 */
void setUp(void)
{
}

/** @brief Unity 在每个测试后调用。 */
void tearDown(void)
{
}

/** 运动参数（与 app/params.c 的默认值一致） */
static const motion_cfg_t MCFG = {
    .v_max = 0.30f,
    .a_max = 0.50f,
    .w_max = 2.0f,
    .aw_max = 4.0f,
    .k_heading = 4.0f,
    .k_dist = 2.0f,
    .track_m = 0.150f,
    .pos_tol_m = 0.01f,
    .ang_tol_rad = 0.02f,
    .timeout_s = 10.0f,
};
static const odom_cfg_t OCFG = {0.065f, 0.150f, 64000.0f};

/** 一次闭环仿真的结果 */
typedef struct
{
    motion_status_t status; /**< 结束状态 */
    double t_s;             /**< 用时 */
    double x, y, th;        /**< 真实终点位姿 */
} run_result_t;

/**
 * @brief 跑一个动作到结束（或 15 s）。
 * @param kind     动作
 * @param a, b     参数（直线：a = 距离；转：a = 角度；到点：a, b = 目标）
 * @param use_gyro true = 陀螺航向，false = 编码器差速航向
 * @return 结果
 */
static run_result_t run(motion_kind_t kind, float a, float b, bool use_gyro)
{
    sim_chassis_t s;
    odom_t o;
    motion_t m;
    sim_init(&s, 0.05, 0.355, 0, 0, 0);
    odom_init(&o, &OCFG, (pose_t){0, 0, 0});
    motion_init(&m, &MCFG);
    if (kind == MOTION_STRAIGHT)
    {
        motion_straight(&m, o.pose, a);
    }
    else if (kind == MOTION_TURN)
    {
        motion_turn(&m, o.pose, a);
    }
    else
    {
        motion_goto(&m, o.pose, a, b);
    }
    float vl = 0;
    float vr = 0;
    motion_status_t st = MOTION_RUNNING;
    double th_prev = 0;
    // 100 Hz 外环：仿真 10 ms → 里程计 → 运动层
    for (int i = 0; i < 1500 && st == MOTION_RUNNING; i++)
    {
        int32_t dl = 0;
        int32_t dr = 0;
        sim_step_10ms(&s, vl, vr, &dl, &dr);
        float dth = (float)(s.th - th_prev);
        th_prev = s.th;
        odom_step(&o, dl, dr, use_gyro ? HEADING_SRC_IMU : HEADING_SRC_ENCODER, dth);
        st = motion_step(&m, o.pose, o.dist_m, 0.01f, &vl, &vr);
    }
    // 停车后再跑 0.3 s 让车停稳（目标为 0），再取终点
    for (int i = 0; i < 30; i++)
    {
        int32_t dl = 0;
        int32_t dr = 0;
        sim_step_10ms(&s, 0, 0, &dl, &dr);
    }
    run_result_t r = {st, s.t_s, s.x, s.y, s.th};
    return r;
}

/** @brief 梯形规划：1 m、0.3 m/s、0.5 m/s²：速度不超 0.3，终点精确 1 m 且速度 0；用时 ≈ 1/0.3 + 0.3/0.5 = 3.93 s。 */
static void test_trapezoid_profile(void)
{
    motion_trap_t t;
    motion_trap_init(&t, 1.0f, 0.3f, 0.5f);
    float vmax = 0;
    int n = 0;
    while (!motion_trap_step(&t, 0.01f) && n < 10000)
    {
        vmax = t.v > vmax ? t.v : vmax;
        n++;
    }
    TEST_ASSERT_TRUE(vmax <= 0.3f + 1e-6f);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 1.0f, t.s);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, t.v);
    TEST_ASSERT_FLOAT_WITHIN(0.05f, 3.93f, (n + 1) * 0.01f);
    // 反向、短距离（三角形曲线）
    motion_trap_init(&t, -0.05f, 0.3f, 0.5f);
    while (!motion_trap_step(&t, 0.01f))
    {
        TEST_ASSERT_TRUE(t.v <= 0.0f);
    }
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, -0.05f, t.s);
}

/** @brief 直线 1 m：终点 x 误差 ≤ 1 cm，横向 ≤ 1 cm，航向 ≤ 1°。 */
static void test_straight_1m(void)
{
    run_result_t r = run(MOTION_STRAIGHT, 1.0f, 0, true);
    printf("straight 1 m: status=%d t=%.2f s end=(%.4f, %.4f) th=%.2f deg\n", r.status, r.t_s, r.x, r.y,
           r.th * 180 / PI_F);
    TEST_ASSERT_EQUAL_INT(MOTION_DONE, r.status);
    TEST_ASSERT_DOUBLE_WITHIN(0.01, 1.0, r.x);
    TEST_ASSERT_DOUBLE_WITHIN(0.01, 0.0, r.y);
    TEST_ASSERT_DOUBLE_WITHIN(DEG(1.0), 0.0, r.th);
}

/** @brief 原地转 90° 和 −180°（陀螺航向）：误差 ≤ 1°，位置几乎不动（≤ 1 cm）。 */
static void test_turns(void)
{
    run_result_t r = run(MOTION_TURN, DEG(90), 0, true);
    printf("turn +90: status=%d t=%.2f s th=%.2f deg pos=(%.4f, %.4f)\n", r.status, r.t_s, r.th * 180 / PI_F, r.x, r.y);
    TEST_ASSERT_EQUAL_INT(MOTION_DONE, r.status);
    TEST_ASSERT_DOUBLE_WITHIN(DEG(1.0), DEG(90), r.th);
    TEST_ASSERT_DOUBLE_WITHIN(0.01, 0.0, hypot(r.x, r.y));
    r = run(MOTION_TURN, DEG(-180), 0, true);
    printf("turn -180: status=%d t=%.2f s th=%.2f deg\n", r.status, r.t_s, r.th * 180 / PI_F);
    TEST_ASSERT_EQUAL_INT(MOTION_DONE, r.status);
    TEST_ASSERT_DOUBLE_WITHIN(DEG(1.0), DEG(-180), r.th);
}

/** @brief 到点 (0.8, 0.6)：陀螺航向误差 ≤ 2 cm；只用编码器航向（无打滑时）同样到位。 */
static void test_goto(void)
{
    run_result_t r = run(MOTION_GOTO, 0.8f, 0.6f, true);
    printf("goto (0.8,0.6) gyro: status=%d t=%.2f s end=(%.4f, %.4f)\n", r.status, r.t_s, r.x, r.y);
    TEST_ASSERT_EQUAL_INT(MOTION_DONE, r.status);
    TEST_ASSERT_DOUBLE_WITHIN(0.02, 0.0, hypot(r.x - 0.8, r.y - 0.6));
    r = run(MOTION_GOTO, 0.8f, 0.6f, false);
    printf("goto (0.8,0.6) encoder heading: status=%d t=%.2f s end=(%.4f, %.4f)\n", r.status, r.t_s, r.x, r.y);
    TEST_ASSERT_EQUAL_INT(MOTION_DONE, r.status);
    TEST_ASSERT_DOUBLE_WITHIN(0.02, 0.0, hypot(r.x - 0.8, r.y - 0.6));
}

/** @brief 超时：轮子被挡住（仿真里把电机增益设成 0）时 10 s 后报 TIMEOUT，两轮目标归零。 */
static void test_timeout_when_blocked(void)
{
    sim_chassis_t s;
    odom_t o;
    motion_t m;
    sim_init(&s, 0.05, 0.0, 0, 0, 0);
    odom_init(&o, &OCFG, (pose_t){0, 0, 0});
    motion_init(&m, &MCFG);
    motion_straight(&m, o.pose, 1.0f);
    float vl = 0;
    float vr = 0;
    motion_status_t st = MOTION_RUNNING;
    int i = 0;
    for (; i < 2000 && st == MOTION_RUNNING; i++)
    {
        int32_t dl = 0;
        int32_t dr = 0;
        sim_step_10ms(&s, vl, vr, &dl, &dr);
        odom_step(&o, dl, dr, HEADING_SRC_ENCODER, 0);
        st = motion_step(&m, o.pose, o.dist_m, 0.01f, &vl, &vr);
    }
    TEST_ASSERT_EQUAL_INT(MOTION_TIMEOUT, st);
    TEST_ASSERT_INT_WITHIN(2, 1001, i);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, vl);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, vr);
}

/** @brief 测试入口。 @return Unity 失败计数 */
int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_trapezoid_profile);
    RUN_TEST(test_straight_1m);
    RUN_TEST(test_turns);
    RUN_TEST(test_goto);
    RUN_TEST(test_timeout_when_blocked);
    return UNITY_END();
}
