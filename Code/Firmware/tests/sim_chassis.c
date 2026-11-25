/**
 * @file sim_chassis.c
 * @brief 差速底盘仿真器的实现，说明见 sim_chassis.h。
 */
#include "sim_chassis.h"

#include <math.h>

#define SIM_CPR 64000.0   /**< 每转计数 */
#define SIM_DEAD 33.0     /**< 死区 ‰ */
#define SIM_WIN 10        /**< 测速窗口 ms */
#define SIM_PI 3.14159265358979

/** 速度环增益（与 app/params.c 默认值一致） */
static speed_pi_cfg_t pi_cfg(double k_nom)
{
    speed_pi_cfg_t c = {10.0f, 160.0f, (float)(1.0 / k_nom), (float)SIM_DEAD, 1000.0f, 0.001f};
    return c;
}

void sim_init(sim_chassis_t *s, double tau_s, double k_rpm, double x0, double y0, double th0)
{
    s->tau_s = tau_s;
    s->k_rpm = k_rpm;
    s->wheel_d_m = 0.065;
    s->track_m = 0.150;
    s->x = x0;
    s->y = y0;
    s->th = th0;
    s->t_s = 0.0;
    s->slip_l = 1.0;
    for (int w = 0; w < 2; w++)
    {
        s->w_rpm[w] = 0.0;
        s->pos_counts[w] = 0.0;
        s->last_read[w] = 0;
        for (int j = 0; j <= SIM_WIN; j++)
        {
            s->hist[w][j] = 0;
        }
        speed_pi_cfg_t c = pi_cfg(0.355);
        speed_pi_init(&s->pi[w], &c);
    }
}

void sim_step_10ms(sim_chassis_t *s, double v_l_ref, double v_r_ref, int32_t *dl, int32_t *dr)
{
    // 线速度 → 输出轴 rpm：v / (π·D) 转每秒 × 60
    double ref[2] = {v_l_ref / (SIM_PI * s->wheel_d_m) * 60.0, v_r_ref / (SIM_PI * s->wheel_d_m) * 60.0};
    for (int k = 0; k < 10; k++)
    {
        double v_wheel[2];
        for (int w = 0; w < 2; w++)
        {
            // 测速（10 ms 窗口）→ 速度环 → 占空比取整 → 一阶电机
            double y = (double)(s->hist[w][SIM_WIN] - s->hist[w][0]) / SIM_CPR * 60.0 / (SIM_WIN * 0.001);
            double u = round(speed_pi_step(&s->pi[w], (float)ref[w], (float)y));
            double wss = fabs(u) > SIM_DEAD ? s->k_rpm * (u - copysign(SIM_DEAD, u)) : 0.0;
            s->w_rpm[w] += (wss - s->w_rpm[w]) * 0.001 / s->tau_s;
            s->pos_counts[w] += s->w_rpm[w] / 60.0 * SIM_CPR * 0.001;
            for (int j = 0; j < SIM_WIN; j++)
            {
                s->hist[w][j] = s->hist[w][j + 1];
            }
            s->hist[w][SIM_WIN] = (long)floor(s->pos_counts[w]);
            v_wheel[w] = s->w_rpm[w] / 60.0 * SIM_PI * s->wheel_d_m;
        }
        // 左轮打滑：轮子转了（编码器计数），车身只按 slip_l 的比例前进
        v_wheel[0] *= s->slip_l;
        // 差速运动学：车体线速度、角速度
        double v = 0.5 * (v_wheel[0] + v_wheel[1]);
        double w = (v_wheel[1] - v_wheel[0]) / s->track_m;
        s->x += v * cos(s->th) * 0.001;
        s->y += v * sin(s->th) * 0.001;
        s->th += w * 0.001;
        s->t_s += 0.001;
    }
    // 交出这 10 ms 的编码器增量
    long now[2] = {s->hist[0][SIM_WIN], s->hist[1][SIM_WIN]};
    *dl = (int32_t)(now[0] - s->last_read[0]);
    *dr = (int32_t)(now[1] - s->last_read[1]);
    s->last_read[0] = now[0];
    s->last_read[1] = now[1];
}
