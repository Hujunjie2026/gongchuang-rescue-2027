/** @file route_control.c
 * @brief 移动目标航向反馈，换算及历史测试来源见 route_control.h。
 */
#include "route_control.h"
#include "motor.h"
#include <stddef.h>

#define FULL_TURN_CDEG 36000 /* 一周 360°，HWT 原始单位 0.01°。 */
/* 下列系数将各项统一积累为万分之一 ‰，最后只舍入一次。 */
#define DIFF_SCALE 10000
#define FORWARD_DIFF_BIAS (-15)   /* 11/18 原控制器的前进配平，‰。 */
#define DIFF_FEEDFORWARD 67       /* 6.7‰/(°/s) × 10000 / 1000。 */
#define DIFF_PROPORTIONAL 400     /* 4‰/° × 10000 / 100。 */
#define DIFF_DAMPING 10           /* 本轮速差阻尼 1‰/(°/s) × 10000 / 1000。 */
#define DIFF_MAX_PERMILLE 180     /* 保留原 30% 实验的整车左右差上限。 */
#define INTEGRAL_DIVISOR 5        /* Ki=2‰/(°·s)：厘度·ms 除以 5 得万分之一 ‰。 */
#define INTEGRAL_LIMIT (50 * DIFF_SCALE * INTEGRAL_DIVISOR) /* 单侧配平最多补偿整车轮差 50‰。 */
#define MAX_INTEGRATION_MS 100u   /* 超过本地控制租期的间隔不可外推误差。 */
#define PIVOT_MAX_PERMILLE 150    /* T7 在 ±150‰ 落地验证过两个原地转向符号。 */
#define PIVOT_STOP_CDEG 200       /* 以下为首版假设，实车待核实：2° 滑行窗口。 */
#define PIVOT_SETTLED_MDPS 4000   /* 窗口内角速不超过 4°/s 才报告到位。 */
#define PIVOT_BREAKAWAY_PERMILLE 65 /* 低角速且仍在窗外时的起转补偿，受调用方上限约束。 */

/** @brief 把 x（‰，int32_t 范围）对称限幅至 ±limit（0..800‰）；纯计算，可重入。 */
static int16_t limit_duty(int32_t x, int16_t limit)
{
    if (x > limit)
        return limit;
    if (x < -limit)
        return -limit;
    return (int16_t)x;
}

/** @brief 目标减实测航向（输入均为 int16_t 厘度），返回 [−18000,18000) 厘度；纯计算。 */
static int32_t heading_error(int16_t target_cdeg, int16_t yaw_cdeg)
{
    // 先扩宽减法，再折回 [−180°,180°)，防止在 ±180° 边界绕远路。
    int32_t error = ((int32_t)target_cdeg - yaw_cdeg) % FULL_TURN_CDEG;
    if (error >= FULL_TURN_CDEG / 2)
        error -= FULL_TURN_CDEG;
    else if (error < -FULL_TURN_CDEG / 2)
        error += FULL_TURN_CDEG;
    return error;
}

/** @brief 按有效轮差余量积分。state、dt_ms 见公开接口；error 为最短角差（厘度），
 * pd 为不含积分的万分之一 ‰，limit 为可用轮差（0..180‰）。返回同 pd 单位的积分补偿。
 */
static int32_t integral_step(route_heading_state_t *state, uint16_t dt_ms, int32_t error,
                             int64_t pd, int16_t limit)
{
    if (limit == 0 || dt_ms > MAX_INTEGRATION_MS)
        state->error_cdeg_ms = 0; // 停驶或漏拍过长，历史偏差不能带入重新起步。
    else
    {
        // 在积分坐标中同时限制存量及可用输出；饱和时只允许向解除饱和的方向更新。
        int32_t old = state->error_cdeg_ms;
        int32_t next = old + error * (int32_t)dt_ms;
        int64_t hi = ((int64_t)limit * DIFF_SCALE - pd) * INTEGRAL_DIVISOR;
        int64_t lo = (-(int64_t)limit * DIFF_SCALE - pd) * INTEGRAL_DIVISOR;
        if (hi > INTEGRAL_LIMIT)
            hi = INTEGRAL_LIMIT;
        if (lo < -INTEGRAL_LIMIT)
            lo = -INTEGRAL_LIMIT;
        if (next > old && next > hi)
            next = hi > old ? (int32_t)hi : old;
        else if (next < old && next < lo)
            next = lo < old ? (int32_t)lo : old;
        state->error_cdeg_ms = next;
    }
    return state->error_cdeg_ms / INTEGRAL_DIVISOR;
}

void route_control_heading_step(route_heading_state_t *state, int16_t base, int16_t target_cdeg,
                                int16_t yaw_cdeg, int32_t target_rate_mdps, int32_t wz_mdps,
                                uint16_t dt_ms, int16_t *left, int16_t *right)
{
    const int32_t error = heading_error(target_cdeg, yaw_cdeg);

    // 用宽整数处理极端速差，正差速产生向右的航向增量；匀速准确跟踪时阻尼为零。
    const int64_t rate_error = (int64_t)target_rate_mdps - wz_mdps;
    const int32_t bias = base < 0 ? -FORWARD_DIFF_BIAS : FORWARD_DIFF_BIAS; // 轮增益差随基础轮速反号。
    int64_t scaled = bias * DIFF_SCALE + (int64_t)DIFF_FEEDFORWARD * target_rate_mdps
                           + DIFF_PROPORTIONAL * error + DIFF_DAMPING * rate_error;
    base = limit_duty(base, MOTOR_TEST_MAX_PERMILLE); // 钳制后绝对值可用 int16_t 表示。
    int16_t limit = limit_duty(base < 0 ? -base : base, DIFF_MAX_PERMILLE); // 慢侧最多降到零。
    if (state != NULL)
        scaled += integral_step(state, dt_ms, error, scaled, limit);
    const int32_t rounded = (int32_t)((scaled + (scaled < 0 ? -DIFF_SCALE / 2 : DIFF_SCALE / 2)) / DIFF_SCALE);
    int16_t diff = limit_duty(rounded, limit); // 左减右为整车差速。
    *left = base;
    *right = base;
    // 前进降低慢侧的正占空比，后退降低慢侧的负占空比幅值，均保持 left−right=diff。
    if ((base >= 0 && diff >= 0) || (base < 0 && diff < 0))
        *right -= diff;
    else
        *left += diff;
}

void route_control_heading(int16_t base, int16_t target_cdeg, int16_t yaw_cdeg, int32_t target_rate_mdps,
                           int32_t wz_mdps, int16_t *left, int16_t *right)
{
    route_control_heading_step(NULL, base, target_cdeg, yaw_cdeg, target_rate_mdps, wz_mdps, 0, left, right);
}

void route_control_straight(int16_t base, int16_t target_cdeg, int16_t yaw_cdeg, int32_t wz_mdps,
                            int16_t *left, int16_t *right)
{
    route_control_heading(base, target_cdeg, yaw_cdeg, 0, wz_mdps, left, right);
}

bool route_control_pivot(int16_t target_cdeg, int16_t yaw_cdeg, int32_t wz_mdps, uint16_t max_permille,
                         int16_t *left, int16_t *right)
{
    int32_t error = heading_error(target_cdeg, yaw_cdeg);
    bool slow = wz_mdps >= -PIVOT_SETTLED_MDPS && wz_mdps <= PIVOT_SETTLED_MDPS;
    if (error >= -PIVOT_STOP_CDEG && error <= PIVOT_STOP_CDEG)
    {
        *left = 0; // 进入窗口即滑行，惯性仍大时留给下一拍复查。
        *right = 0;
        return slow;
    }

    // 每侧 u=8·e−2·w（‰，e 为度，w 为 °/s）；朝目标转得越快，输出越小。
    int32_t duty = (int32_t)((80 * error - 2 * (int64_t)wz_mdps) / 1000);
    if (slow && duty > -PIVOT_BREAKAWAY_PERMILLE && duty < PIVOT_BREAKAWAY_PERMILLE)
        duty = error > 0 ? PIVOT_BREAKAWAY_PERMILLE : -PIVOT_BREAKAWAY_PERMILLE;
    int16_t limit = max_permille > PIVOT_MAX_PERMILLE ? PIVOT_MAX_PERMILLE : (int16_t)max_permille;
    *left = limit_duty(duty, limit); // HWT 右正，正差速需要左进右退。
    *right = -*left;
    return false;
}
