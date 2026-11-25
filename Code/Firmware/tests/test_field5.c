/**
 * @file test_field5.c
 * @brief 通过 field5.h 的任务接口重放 5 m 方场路线，检验段末放行与撤驱动。
 * 编码器方向依据 Docs/tests/measurement-guide.md T7，距离按输出轴每转行程换算。
 * 各拍反馈由独立的理想运动生成，不用控制器输出反推位置，也不模拟电机响应。
 */
#include "field5.h"
#include "encoder_calc.h"
#include "unity.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum { TICK_MS = 10, REST_MS = 800, INITIAL_YAW_CDEG = 15000 };
static route_feedback_t feedback;
static int16_t target, left, right;

/** @brief 每例从静止、有效的车体快照开始；非零编码器原点可检出误用累计里程。 */
void setUp(void)
{
    feedback = (route_feedback_t){
        .enc = {12345, -67890}, .yaw_cdeg = INITIAL_YAW_CDEG, .acc_mg = {0, 0, -1000},
        .hwt_valid = true, .imu_valid = true, .selftest_passed = true, .hwt_ms = 1000,
        .imu_us = 1000000
    };
    field5_begin(&feedback);
}

/** @brief 主机测试没有外设或需释放的资源。 */
void tearDown(void) {}

/** @brief 将本路线累计航向（0.01°）折回 HWT101 的有符号半圈区间。 */
static int16_t wrapped_yaw(int32_t angle)
{
    return (int16_t)(((angle + 54000) % 36000) - 18000);
}

/** @brief 将正向行程（mm，最多一条直线段）换算为最接近的输出轴编码器计数。 */
static int32_t counts_for_mm(double mm)
{
    return (int32_t)(mm * ENCODER_COUNTS_PER_REV / FIELD5_TRAVEL_PER_REV_MM + 0.5);
}

/** @brief 推进一拍新鲜反馈并调用实际 API；段号 0..8，phase 为段内毫秒。 */
static bool update(unsigned step, uint32_t phase)
{
    feedback.hwt_ms += TICK_MS;
    feedback.imu_us += TICK_MS * 1000u;
    return field5_update(step, phase, &feedback, &target, &left, &right);
}

/** @brief 检查九段顺序和总时限；允许主任务按车体尺寸缩短直线段。 */
static void plan_geometry(void)
{
    static const int16_t turns[] = {0, 9000, 0, -9000, 0, -9000, 0, -9000, 0};
    uint32_t total_ms = 0;
    // 用户确认含履带直径 60 mm；检查公开换算与独立的几何周长相符。
    TEST_ASSERT_EQUAL_INT32(64000, ENCODER_COUNTS_PER_REV);
    TEST_ASSERT_TRUE(FIELD5_TRAVEL_PER_REV_MM > 188.49 && FIELD5_TRAVEL_PER_REV_MM < 188.50);
    TEST_ASSERT_EQUAL_UINT(9, FIELD5_STEPS);
    for (unsigned step = 0; step < FIELD5_STEPS; ++step)
    {
        const field5_leg_t *leg = &field5_plan[step];
        TEST_ASSERT_EQUAL_INT16(turns[step], leg->turn_cdeg);
        if (turns[step] != 0)
            TEST_ASSERT_EQUAL_INT16(0, leg->travel_mm);
        else
            TEST_ASSERT_TRUE(leg->travel_mm > 0 && leg->travel_mm <= (step == 0 ? 1200 : 800));
        total_ms += leg->slot_ms;
    }
    TEST_ASSERT_EQUAL_UINT32(47000, total_ms);
}

/** @brief 首段在截止当拍刚走到目标，编码器仍在前进；位置达标不能代替静止验收。 */
static void moving_at_deadline(void)
{
    const field5_leg_t *leg = &field5_plan[0];
    const int32_t start_a = feedback.enc[0], start_b = feedback.enc[1];
    const int32_t counts = counts_for_mm(leg->travel_mm);
    field5_enter(0, &feedback);
    for (uint32_t phase = 0; phase <= leg->slot_ms; phase += TICK_MS)
    {
        int32_t delta = (int32_t)((int64_t)counts * phase / leg->slot_ms);
        feedback.enc[0] = start_a + delta;
        feedback.enc[1] = start_b - delta;
        bool accepted = update(0, phase);
        // 即使到限当拍由 update 直接报失败，仍不得给出可换段状态。
        if (phase < leg->slot_ms)
            TEST_ASSERT_TRUE(accepted);
        TEST_ASSERT_FALSE(field5_reached());
    }
}

/** @brief 首段末 200 ms 双轮仍以 18 mm/s 缓行，截止时距离刚好达标，逐拍均不可换段。 */
static void creeping_at_deadline(void)
{
    enum { CREEP_MS = 200, CREEP_MM_PER_S = 18 };
    const field5_leg_t *leg = &field5_plan[0];
    const int32_t start_a = feedback.enc[0], start_b = feedback.enc[1];
    TEST_ASSERT_TRUE(leg->slot_ms > CREEP_MS);
    const uint32_t approach_ms = leg->slot_ms - CREEP_MS;
    const double approach_mm = leg->travel_mm - CREEP_MM_PER_S * CREEP_MS / 1000.0;
    field5_enter(0, &feedback);
    for (uint32_t phase = 0; phase <= leg->slot_ms; phase += TICK_MS)
    {
        // 按累计位置量化编码器，保留每 10 ms 的 0.18 mm 位移及整个窗口的 3.6 mm 行程。
        double mm = phase <= approach_ms ? approach_mm * phase / approach_ms
                                        : approach_mm + CREEP_MM_PER_S * (phase - approach_ms) / 1000.0;
        int32_t counts = counts_for_mm(mm);
        feedback.enc[0] = start_a + counts;
        feedback.enc[1] = start_b - counts;
        bool accepted = update(0, phase);
        if (phase < leg->slot_ms)
            TEST_ASSERT_TRUE(accepted);
        TEST_ASSERT_FALSE(field5_reached());
    }
}

/** @brief 重放前 count 段（1..9）；每次换段均保留累计计数和真实航向。 */
static void replay_ideal_legs(unsigned count)
{
    int32_t heading = INITIAL_YAW_CDEG;
    for (unsigned step = 0; step < count; ++step)
    {
        const field5_leg_t *leg = &field5_plan[step];
        const bool pivot = leg->turn_cdeg != 0;
        const int32_t start_a = feedback.enc[0], start_b = feedback.enc[1];
        bool drove = false;
        TEST_ASSERT_TRUE(leg->slot_ms > REST_MS);
        const int32_t move_ms = leg->slot_ms - REST_MS;
        // 原地转动时两侧模拟等量反向滚动；100 mm 只是测试轮行程，不用它估算航向。
        const int32_t counts = counts_for_mm(pivot ? 100 : leg->travel_mm);
        field5_enter(step, &feedback);
        for (uint32_t phase = 0; phase <= leg->slot_ms; phase += TICK_MS)
        {
            int32_t moving_ms = phase < (uint32_t)move_ms ? (int32_t)phase : move_ms;
            int32_t delta = (int32_t)((int64_t)counts * moving_ms / move_ms);
            int32_t yaw = heading + leg->turn_cdeg * moving_ms / move_ms;
            int16_t previous_yaw = feedback.yaw_cdeg;
            feedback.yaw_cdeg = wrapped_yaw(yaw);
            feedback.wz_mdps = wrapped_yaw(feedback.yaw_cdeg - previous_yaw) * (10000 / TICK_MS);
            // 正向时右 A 增、左 B 减；右转时右轮后退、左轮前进。
            feedback.enc[0] = start_a + (pivot && leg->turn_cdeg > 0 ? -delta : delta);
            feedback.enc[1] = start_b + (pivot && leg->turn_cdeg < 0 ? delta : -delta);
            TEST_ASSERT_TRUE(update(step, phase));
            if (pivot)
            {
                TEST_ASSERT_EQUAL_INT(0, (int)left + right);
                if (phase < (uint32_t)move_ms && left != 0)
                    drove |= (left > 0) == (leg->turn_cdeg > 0);
            }
            else
                drove |= left > 0 && right > 0;

            // 反馈已抵达目标，从此直至时隙结束不应再次驱动。
            if (phase >= (uint32_t)move_ms)
            {
                TEST_ASSERT_EQUAL_INT16(0, left);
                TEST_ASSERT_EQUAL_INT16(0, right);
            }
            if (phase < (uint32_t)move_ms / 2u)
                TEST_ASSERT_FALSE(field5_reached());
        }
        heading += leg->turn_cdeg;
        TEST_ASSERT_TRUE(drove);
        TEST_ASSERT_EQUAL_INT16(0, wrapped_yaw(target - wrapped_yaw(heading)));
        TEST_ASSERT_TRUE(field5_reached());
    }
}

/** @brief 全部九段都必须在各自截止时静止到位。 */
static void ideal_nine_legs(void) { replay_ideal_legs(FIELD5_STEPS); }

/** @brief 重放错误轮程，两个参数为相对理想行程的有符号倍数（−1..3）；拒绝或到期未达均不可换段。 */
static void replay_bad_travel(int right_factor, int left_factor)
{
    const field5_leg_t *leg = &field5_plan[0];
    const int32_t start_a = feedback.enc[0], start_b = feedback.enc[1];
    const int32_t counts = counts_for_mm(leg->travel_mm);
    field5_enter(0, &feedback);
    for (uint32_t phase = 0; phase <= leg->slot_ms; phase += TICK_MS)
    {
        // 与理想轨迹采用相同的段末静止时间，避免仅因尚未停稳而拒绝。
        uint32_t move_ms = leg->slot_ms - REST_MS;
        uint32_t elapsed = phase < move_ms ? phase : move_ms;
        int32_t delta = (int32_t)((int64_t)counts * elapsed / move_ms);
        feedback.enc[0] = start_a + right_factor * delta;
        feedback.enc[1] = start_b - left_factor * delta;
        bool accepted = update(0, phase);
        TEST_ASSERT_FALSE(field5_reached());
        if (!accepted)
            break;
    }
}

/** @brief 只有时钟推进时，首段不得通过。 */
static void stalled(void) { replay_bad_travel(0, 0); }
/** @brief 右轮倒行、左轮多走，两轮有符号平均值恰好到位，仍须拒绝。 */
static void wrong_right(void) { replay_bad_travel(-1, 3); }
/** @brief 对称地验证左轮倒行，不能仅凭两轮平均里程放行。 */
static void wrong_left(void) { replay_bad_travel(3, -1); }
/** @brief 两轮均倒行时，行程绝对值虽正确仍不得通过。 */
static void backward(void) { replay_bad_travel(-1, -1); }

/** @brief 注入单拍 90° 跳变；此前反馈正常，故障当拍必须拒绝继续驱动。 */
static void yaw_jump(void)
{
    field5_enter(0, &feedback);
    TEST_ASSERT_TRUE(update(0, 0));
    feedback.yaw_cdeg = wrapped_yaw(INITIAL_YAW_CDEG + 9000);
    TEST_ASSERT_FALSE(update(0, TICK_MS));
    TEST_ASSERT_FALSE(field5_reached());
}

/** @brief 原地转期间，编码器及角速度始终静止，仅航向单拍跳到目标，不能算完成转向。 */
static void pivot_yaw_jump(void)
{
    replay_ideal_legs(1);
    field5_enter(1, &feedback);
    TEST_ASSERT_TRUE(update(1, 0));
    // 10 ms 内读数跳 90°，而两履带未转。随后保持这组读数直到时限。
    feedback.yaw_cdeg = wrapped_yaw(feedback.yaw_cdeg + field5_plan[1].turn_cdeg);
    for (uint32_t phase = TICK_MS; phase <= field5_plan[1].slot_ms; phase += TICK_MS)
    {
        if (!update(1, phase))
            return; // 与 runner 一致：任何一拍拒绝即终止，不能进入下一段。
    }
    TEST_ASSERT_FALSE_MESSAGE(field5_reached(), "pivot passed its deadline after one 90-degree yaw jump");
}

/** @brief 逐行回放 T7 首轮实录（50 ms），观察已知滞转时的反事实驱动和原有中止。 */
static void replay_stall(bool paired)
{
    FILE *csv = fopen(T7_FIELD_RECORD, "r");
    TEST_ASSERT_NOT_NULL(csv);
    char line[512];
    TEST_ASSERT_NOT_NULL(fgets(line, sizeof line, csv));
    unsigned frames = 0;
    int peak = 0;
    bool aborted = false;
    while (fgets(line, sizeof line, csv))
    {
        // 以原始累计计数、HWT 航向及 BMI 六轴覆盖当前快照，保持跨段连续。
        int32_t v[25];
        char *token = strtok(line, ",");
        for (unsigned col = 0; col < 25; ++col)
        {
            TEST_ASSERT_NOT_NULL(token);
            v[col] = (int32_t)strtol(token, NULL, 10);
            token = strtok(NULL, ",");
        }
        feedback.enc[0] = v[4];
        feedback.enc[1] = v[5];
        feedback.hwt_ms = v[6];
        feedback.yaw_cdeg = (int16_t)v[7];
        feedback.wz_mdps = v[9];
        feedback.imu_us = v[10];
        memcpy(feedback.acc_mg, v+11, sizeof feedback.acc_mg);
        memcpy(feedback.gyro_mdps, v+14, sizeof feedback.gyro_mdps);
        feedback.hwt_valid = v[21];
        feedback.imu_valid = v[22];
        // v1 日志没有按各自时基记录的读取年龄，两种配对资格分别回放。
        feedback.rate_pair_fresh = paired;
        if (frames++ == 0)
        {
            field5_begin(&feedback);
            field5_enter(0, &feedback);
        }
        if (v[0] == 7000)
        {
            TEST_ASSERT_TRUE(field5_update(0, 7000, &feedback, &target, &left, &right));
            TEST_ASSERT_TRUE(field5_reached());
            field5_enter(1, &feedback);
        }
        bool accepted = field5_update(v[1], v[0] - v[1]*7000, &feedback, &target, &left, &right);
        TEST_ASSERT_EQUAL_INT(!v[24], accepted);
        if (v[0] >= 10100 && accepted)
        {
            TEST_ASSERT_EQUAL_INT(70, v[19]);
            TEST_ASSERT_EQUAL_INT(-left, right);
            TEST_ASSERT_TRUE(left >= 0 && left <= 150);
            if (left > peak) peak = left;
        }
        aborted = !accepted;
    }
    fclose(csv);
    TEST_ASSERT_EQUAL_UINT(216, frames);
    TEST_ASSERT_TRUE(aborted);
    TEST_ASSERT_EQUAL_INT(150, peak);
}

/** @brief 对同一现场输入分别验证 BMI 参与和回退两条路径。 */
static void recorded_stall(void)
{
    replay_stall(false);
    replay_stall(true);
}

/** @brief 带 75‰ 对转死区的离线平台；将双轮输出回授为下一拍的计数和两路角速。 */
static void deadzone_nine_legs(void)
{
    // 沿用 test_nrf_run_firmware.py 的一阶模型：τ=100 ms，满量程 930/900 mm/s，
    // 仿真正向转动的等效轮距为 400 mm。该几何仅用于生成输入。
    double vl = 0, vr = 0, sl = 0, sr = 0, yaw = INITIAL_YAW_CDEG / 100.0;
    int32_t origin_a = feedback.enc[0], origin_b = feedback.enc[1];
    feedback.rate_pair_fresh = true;
    for (unsigned step = 0; step < FIELD5_STEPS; ++step)
    {
        field5_enter(step, &feedback);
        TEST_ASSERT_TRUE(field5_update(step, 0, &feedback, &target, &left, &right));
        for (unsigned phase = TICK_MS; phase <= field5_plan[step].slot_ms; phase += TICK_MS)
        {
            // 假设对转驱动低于阈值时两侧均无牵引，仅余惯性；保持 10 ms 原控制节拍。
            bool slipping = left * right < 0 && abs(left) < 75 && abs(right) < 75;
            vl += ((slipping ? 0 : 0.93 * left) - vl) * 0.1;
            vr += ((slipping ? 0 : 0.90 * right) - vr) * 0.1;
            sl += vl * 0.010;
            sr += vr * 0.010;
            double rate_dps = (vl - vr) * (180.0 / 3.141592653589793) / 400.0;
            yaw += rate_dps * 0.010;
            feedback.yaw_cdeg = wrapped_yaw((int32_t)lround(yaw * 100.0));
            feedback.wz_mdps = feedback.gyro_mdps[2] = (int32_t)lround(rate_dps * 1000.0);
            feedback.enc[0] = origin_a + (int32_t)lround(sr * ENCODER_COUNTS_PER_REV / FIELD5_TRAVEL_PER_REV_MM);
            feedback.enc[1] = origin_b - (int32_t)lround(sl * ENCODER_COUNTS_PER_REV / FIELD5_TRAVEL_PER_REV_MM);
            TEST_ASSERT_TRUE(update(step, phase));
            if (field5_plan[step].turn_cdeg)
                TEST_ASSERT_TRUE(left == -right && abs(left) <= 150);
        }
        TEST_ASSERT_TRUE(field5_reached());
        TEST_ASSERT_EQUAL_INT(0, abs(left) + abs(right));
    }
}

/** @brief 注册独立用例，使用仓库的主机 Unity 入口。 */
int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(plan_geometry);
    RUN_TEST(ideal_nine_legs);
    RUN_TEST(moving_at_deadline);
    RUN_TEST(creeping_at_deadline);
    RUN_TEST(stalled);
    RUN_TEST(wrong_right);
    RUN_TEST(wrong_left);
    RUN_TEST(backward);
    RUN_TEST(yaw_jump);
    RUN_TEST(pivot_yaw_jump);
    RUN_TEST(recorded_stall);
    RUN_TEST(deadzone_nine_legs);
    return UNITY_END();
}
