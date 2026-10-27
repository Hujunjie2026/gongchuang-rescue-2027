/**
 * @file test_speed_sim.c
 * @brief 速度环仿真：用固件里的 speed_pi（control/speed_pi.c）驱动一个电机模型，检查阶跃、负载突变、饱和恢复。
 *
 * 电机模型（参数来源）：
 *   - 静态：转速 = K ×（占空比 − 33‰），|占空比| ≤ 33‰ 时不转。K = 0.355 rpm/‰ 由 T10 三个点拟合
 *     （100‰ → 24 rpm、200‰ → 62 rpm、300‰ → 95 rpm，12.5 V）。
 *   - 动态：一阶惯性 dω/dt = (ω_ss − ω)/τ。τ **没有实测**（T11 台架时测），仿真取 20 / 50 / 100 ms 三档；
 *     K 取标称 ±15%（电池电压 11.1–12.6 V 的变化 + 两个电机的差异，T10 两电机差约 5%）。
 *   - 测速：64000 计数/转（500 线 × 4 × 32，T10），1 kHz 控制、10 ms 窗口差分（与 encoder 模块的做法一致），
 *     即测速有约 5 ms 延迟和 0.094 rpm 的量化。占空比按整数 ‰ 输出（motor_set 的分辨率）。
 * 判定（按 system-design.md 对底盘的要求自定，见提交说明）：
 *   阶跃 0 → 150 rpm：上升时间（10–90%）≤ 150 ms、超调 ≤ 5%、稳态误差 ≤ 1%（全部 9 种组合）；
 *   稳态时加 50‰ 负载：150 ms 内回到 ±2%；目标 400 rpm（超过满速）饱和 600 ms 后降到 100 rpm：350 ms 内进 ±2%。
 *   饱和恢复慢在「目标突降 → 比例项一下打到反向制动 → 10 ms 测速窗口滞后 → 回弹」，之后靠积分慢慢收；
 *   试过三种改法都没变快（比例作用在测量上、目标限速 2000–5000 rpm/s、抗饱和区间包含 0），所以保留原结构，
 *   这个工况（满速直接降到 100 rpm）由上层运动规划限加速度来避免。
 * 运行时打印各组合的指标（ctest -V 可见），记录进 Docs/tests/measurement-guide.md T11「仿真」。
 */
#include "unity.h"
#include "speed_pi.h"

#include <math.h>
#include <stdio.h>

#define DT_S 0.001f        /**< 控制周期 1 ms */
#define CPR 64000.0        /**< 每转计数 */
#define WIN_MS 10          /**< 测速窗口 ms */
#define K_NOM 0.355        /**< 标称电机增益 rpm/‰ */
#define U_DEAD 33.0        /**< 静摩擦死区 ‰ */

/** 选定的增益（与 app/params.c 的默认值一致：kp 10、ki 160、kff = 1 / 0.355 ≈ 2.817、u0 33） */
static const speed_pi_cfg_t CFG = {10.0f, 160.0f, (float)(1.0 / K_NOM), (float)U_DEAD, 1000.0f, DT_S};

/** 一次仿真的结果 */
typedef struct
{
    double rise_s;    /**< 10–90% 上升时间 */
    double over_pct;  /**< 超调 % */
    double ss_pct;    /**< 稳态误差 %（最后 150 ms 平均） */
    double settle_s;  /**< 扰动 / 目标变化后进入 ±2% 并保持的时间 */
} sim_result_t;

/** @brief Unity 在每个测试前调用。 */
void setUp(void)
{
}

/** @brief Unity 在每个测试后调用。 */
void tearDown(void)
{
}

/**
 * @brief 跑一次仿真。
 * @param tau     电机时间常数 s
 * @param k       电机增益 rpm/‰
 * @param ref1    0 时刻起的目标 rpm
 * @param t_chg   目标 / 负载变化时刻 s（< 0 不变）
 * @param ref2    变化后的目标 rpm
 * @param load    变化后加的负载（等效占空比 ‰）
 * @param t_end   总时长 s
 * @return 指标（上升时间、超调针对 ref1；settle 针对 t_chg 之后、以 ref2 为准）
 */
static sim_result_t run(double tau, double k, double ref1, double t_chg, double ref2, double load, double t_end)
{
    speed_pi_t pi;
    speed_pi_init(&pi, &CFG);
    double w = 0.0;   // 真实转速 rpm
    double pos = 0.0; // 编码器累计计数（连续值）
    long hist[WIN_MS + 1] = {0};
    int n = (int)(t_end / DT_S);
    int i_chg = t_chg >= 0 ? (int)(t_chg / DT_S) : n;
    int t10 = -1;
    int t90 = -1;
    double peak = 0.0;
    double ss_sum = 0.0;
    int ss_n = 0;
    int last_out = i_chg; // 最后一次在 ±2% 之外的时刻
    for (int i = 0; i < n; i++)
    {
        double ref = (i < i_chg) ? ref1 : ref2;
        double ld = (i < i_chg) ? 0.0 : load;
        // 测速：窗口内计数差 → rpm
        double y = (double)(hist[WIN_MS] - hist[0]) / CPR * 60.0 / (WIN_MS * DT_S);
        // 控制：输出取整到 1‰
        double u = round(speed_pi_step(&pi, (float)ref, (float)y));
        // 电机：死区 + 一阶
        double ue = u - ld;
        double wss = fabs(ue) > U_DEAD ? k * (ue - copysign(U_DEAD, ue)) : 0.0;
        w += (wss - w) * DT_S / tau;
        pos += w / 60.0 * CPR * DT_S;
        for (int j = 0; j < WIN_MS; j++)
        {
            hist[j] = hist[j + 1];
        }
        hist[WIN_MS] = (long)floor(pos);
        // 指标
        if (i < i_chg)
        {
            if (t10 < 0 && w >= 0.1 * ref1)
            {
                t10 = i;
            }
            if (t90 < 0 && w >= 0.9 * ref1)
            {
                t90 = i;
            }
            peak = w > peak ? w : peak;
            if (i >= i_chg - 150)
            {
                ss_sum += w;
                ss_n++;
            }
        }
        else if (fabs(w - ref2) > 0.02 * fabs(ref2))
        {
            last_out = i;
        }
    }
    sim_result_t r;
    r.rise_s = (t10 >= 0 && t90 >= 0) ? (t90 - t10) * DT_S : 1e9;
    r.over_pct = peak > ref1 ? (peak - ref1) / ref1 * 100.0 : 0.0;
    r.ss_pct = ss_n ? fabs(ss_sum / ss_n - ref1) / ref1 * 100.0 : 1e9;
    r.settle_s = (last_out - i_chg) * DT_S;
    return r;
}

/** 9 种组合：τ 20 / 50 / 100 ms × K 标称 ×0.85 / ×1 / ×1.15 */
static const double TAUS[3] = {0.02, 0.05, 0.1};
static const double KS[3] = {0.85, 1.0, 1.15};

/** @brief 阶跃 0 → 150 rpm：每种组合都满足上升时间、超调、稳态误差要求。 */
static void test_step_response_all_plants(void)
{
    printf("step 0->150 rpm: tau_ms k_scale rise_ms overshoot_%% ss_err_%%\n");
    for (int a = 0; a < 3; a++)
    {
        for (int b = 0; b < 3; b++)
        {
            sim_result_t r = run(TAUS[a], K_NOM * KS[b], 150.0, 0.6, 150.0, 0.0, 0.6);
            printf("  %3.0f %4.2f %6.1f %6.2f %6.3f\n", TAUS[a] * 1000, KS[b], r.rise_s * 1000, r.over_pct,
                   r.ss_pct);
            TEST_ASSERT_TRUE(r.rise_s <= 0.150);
            TEST_ASSERT_TRUE(r.over_pct <= 5.0);
            TEST_ASSERT_TRUE(r.ss_pct <= 1.0);
        }
    }
}

/** @brief 稳态 150 rpm 时突加 50‰ 负载（约 18 rpm 的掉速量）：150 ms 内回到 ±2%。 */
static void test_load_step_recovers(void)
{
    printf("load +50 permille at 150 rpm: tau_ms k_scale settle_ms\n");
    for (int a = 0; a < 3; a++)
    {
        for (int b = 0; b < 3; b++)
        {
            sim_result_t r = run(TAUS[a], K_NOM * KS[b], 150.0, 0.6, 150.0, 50.0, 1.2);
            printf("  %3.0f %4.2f %6.1f\n", TAUS[a] * 1000, KS[b], r.settle_s * 1000);
            TEST_ASSERT_TRUE(r.settle_s <= 0.150);
        }
    }
}

/** @brief 目标 400 rpm（满速约 343 rpm，输出顶到 1000‰）饱和后降到 100 rpm：350 ms 内进 ±2%（不发散、不长时间卡在饱和）。 */
static void test_saturation_recovery(void)
{
    printf("saturate at 400 rpm then 100 rpm: tau_ms k_scale settle_ms\n");
    for (int a = 0; a < 3; a++)
    {
        for (int b = 0; b < 3; b++)
        {
            sim_result_t r = run(TAUS[a], K_NOM * KS[b], 400.0, 0.6, 100.0, 0.0, 1.2);
            printf("  %3.0f %4.2f %6.1f\n", TAUS[a] * 1000, KS[b], r.settle_s * 1000);
            TEST_ASSERT_TRUE(r.settle_s <= 0.350);
        }
    }
}

/** @brief 控制器本身：目标 0、测量 0 时输出 0（停车时不推）；输出不超过 ±u_max。 */
static void test_zero_and_limits(void)
{
    speed_pi_t pi;
    speed_pi_init(&pi, &CFG);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, speed_pi_step(&pi, 0.0f, 0.0f));
    for (int i = 0; i < 1000; i++)
    {
        float u = speed_pi_step(&pi, 1000.0f, 0.0f);
        TEST_ASSERT_TRUE(u <= 1000.0f && u >= -1000.0f);
    }
    TEST_ASSERT_EQUAL_FLOAT(1000.0f, speed_pi_step(&pi, 1000.0f, 0.0f));
    // 反向目标：前馈起步量反号
    speed_pi_reset(&pi);
    float u = speed_pi_step(&pi, -100.0f, -100.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, -(float)U_DEAD - 100.0f / (float)K_NOM, u);
}

/** @brief 测试入口。 @return Unity 失败计数 */
int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_zero_and_limits);
    RUN_TEST(test_step_response_all_plants);
    RUN_TEST(test_load_step_recovers);
    RUN_TEST(test_saturation_recovery);
    return UNITY_END();
}
