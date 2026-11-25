/** @file route_feedback.c @brief T7 实录支持的轮程与角速观测，见 Docs/tests/data/T7/run-6b05dd31.csv。
 * 两轮行程由有符号计数差乘 πD/N 得到，车体平移为两轮均值；航向直接取 HWT。
 * 合格时 w = w_hwt + (w_bmi_z − w_hwt)/2。两路同号来自装车 T7 动态记录；
 * 等权仅是有界阻尼设计，不声称两路方差相同。不以未标定的履带有效轮距推算角度。
 */
#include "route_feedback.h"
#include "encoder_calc.h"
#include <math.h>
#include <stdlib.h>

bool route_feedback_delta(const route_feedback_t *before, const route_feedback_t *after,
                          uint32_t dt_ms, float *dl, float *dr)
{
    const float mm_per_count = ROUTE_TRAVEL_PER_REV_MM / ENCODER_COUNTS_PER_REV;
    // 模减允许有符号总计回绕；右 A 前进为正，左 B 前进为负。
    *dr = (int32_t)((uint32_t)after->enc[0] - (uint32_t)before->enc[0]) * mm_per_count;
    *dl = -(float)(int32_t)((uint32_t)after->enc[1] - (uint32_t)before->enc[1]) * mm_per_count;
    // 保留 field5 的 2 m/s + 8 mm、200°/s + 3° 跳变包络；两类增量分别按各自时钟检查。
    uint32_t sample_ms = after->hwt_ms - before->hwt_ms;
    int angle = abs((int)after->yaw_cdeg - before->yaw_cdeg);
    return after->hwt_valid && abs((int)after->yaw_cdeg) <= 18000 &&
           after->wz_mdps >= -200000 && after->wz_mdps <= 200000 &&
           dt_ms <= ROUTE_FRESH_MS && sample_ms <= ROUTE_FRESH_MS &&
           abs(angle > 18000 ? angle - 36000 : angle) <= (int)(300 + 20 * sample_ms) &&
           fabsf(*dl) <= 8.0f + 2.0f * dt_ms && fabsf(*dr) <= 8.0f + 2.0f * dt_ms;
}

int32_t route_feedback_rate(const route_feedback_t *f)
{
    // T7 正常右转 53 个 |w_hwt|>5°/s 样本，两路残差最大 4394 mdps。
    // 5°/s 创新门限令单拍融合对阻尼的影响最多 2.5°/s。
    int64_t residual = (int64_t)f->gyro_mdps[2] - f->wz_mdps;
    if (!f->hwt_valid || !f->imu_valid || !f->rate_pair_fresh ||
        residual < -5000 || residual > 5000)
        return f->wz_mdps;
    // T7 平放时 Z 轴约 −1 g，横倒、翻面时原装车 Z 轴不再代表航向。
    if (f->acc_mg[2] > -800) return f->wz_mdps;
    // 正常右转合加速度 950..1101 mg，暂用 0.8..1.2 g 排除强冲击或缺失帧。
    // 先逐轴限幅再平方，使异常 int32_t 输入也不会溢出。
    int32_t norm_sq = 0;
    for (unsigned i = 0; i < 3; ++i)
    {
        int32_t a = f->acc_mg[i];
        if (a < -1200 || a > 1200) return f->wz_mdps;
        norm_sq += a * a;
    }
    if (norm_sq < 800 * 800 || norm_sq > 1200 * 1200) return f->wz_mdps;
    return f->wz_mdps + (int32_t)(residual / 2);
}
