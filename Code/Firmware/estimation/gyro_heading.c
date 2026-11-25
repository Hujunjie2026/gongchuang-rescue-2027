/**
 * @file gyro_heading.c
 * @brief 陀螺航向增量与零偏学习的实现，原理见 gyro_heading.h。
 */
#include "gyro_heading.h"

void gyro_heading_init(gyro_heading_t *g, float sign)
{
    g->bias_rad_s = 0.0f;
    g->sign = (sign < 0.0f) ? -1.0f : 1.0f;
    g->learned = false;
    g->still_s = 0.0f;
}

float gyro_heading_step(gyro_heading_t *g, float w_rad, float dt, bool still)
{
    // 静止：零偏往读数拉（α = dt / τ，限到 1 以内），并且不积分（静止时航向不该变，积分只会累积噪声）
    if (still)
    {
        float a = dt / GYRO_BIAS_TAU_S;
        if (a > 1.0f)
        {
            a = 1.0f;
        }
        g->bias_rad_s += a * (w_rad - g->bias_rad_s);
        g->still_s += dt;
        if (g->still_s >= GYRO_BIAS_TAU_S)
        {
            g->learned = true;
        }
        return 0.0f;
    }
    // 运动：扣零偏、乘安装方向、积分一步
    return g->sign * (w_rad - g->bias_rad_s) * dt;
}
