/**
 * @file odometry.c
 * @brief 里程计的实现，原理见 odometry.h。
 */
#include "odometry.h"

#include <math.h>

/** π（float） */
#define ODOM_PI 3.14159265358979f

heading_src_t odom_pick_source(bool hwt_ok, bool imu_ok)
{
    // 优先级：HWT101 > IMU > 编码器
    if (hwt_ok)
    {
        return HEADING_SRC_HWT101;
    }
    return imu_ok ? HEADING_SRC_IMU : HEADING_SRC_ENCODER;
}

void odom_init(odom_t *o, const odom_cfg_t *cfg, pose_t start)
{
    o->cfg = *cfg;
    o->pose = start;
    o->pose.theta_rad = odom_wrap_pi(start.theta_rad);
    o->dist_m = 0.0f;
    o->src = HEADING_SRC_ENCODER;
}

float odom_wrap_pi(float a)
{
    // 一次最多绕几圈（调用方的增量很小），用循环折回足够
    while (a > ODOM_PI)
    {
        a -= 2.0f * ODOM_PI;
    }
    while (a <= -ODOM_PI)
    {
        a += 2.0f * ODOM_PI;
    }
    return a;
}

void odom_step(odom_t *o, int32_t dl_counts, int32_t dr_counts, heading_src_t src, float dtheta_ext)
{
    const odom_cfg_t *c = &o->cfg;
    // 计数 → 弧长：每计数走 π·轮径 / 每转计数
    float m_per_count = ODOM_PI * c->wheel_diam_m / c->counts_per_rev;
    float dl = (float)dl_counts * m_per_count;
    float dr = (float)dr_counts * m_per_count;
    float ds = 0.5f * (dl + dr);
    // 航向增量：外部陀螺优先，没有就用差速
    float dth = (src == HEADING_SRC_ENCODER) ? (dr - dl) / c->track_m : dtheta_ext;
    // 中点航向积分位置
    float th_mid = o->pose.theta_rad + 0.5f * dth;
    o->pose.x_m += ds * cosf(th_mid);
    o->pose.y_m += ds * sinf(th_mid);
    o->pose.theta_rad = odom_wrap_pi(o->pose.theta_rad + dth);
    o->dist_m += ds;
    o->src = src;
}
