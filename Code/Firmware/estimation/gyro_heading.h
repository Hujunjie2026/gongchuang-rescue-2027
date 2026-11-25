/**
 * @file gyro_heading.h
 * @brief 陀螺 Z 轴角速度 → 航向增量（纯逻辑），静止时自动学零偏。模块前缀 gyro_heading_。
 *
 * 用于 BMI323 Z 轴积分（HWT101 到货前的航向来源，odometry.h）。T13 实测 BMI323 静止时 Z 轴 σ ≈ 90 mdps，
 * 零偏未测；积分 1 分钟、零偏 0.5 °/s 就会漂 30°，所以必须扣零偏：车静止（两轮编码器增量都为 0）时，
 * 用一阶低通把零偏估计往当前读数拉。
 *
 * 原理速读：
 *   ω_true ≈ sign · (ω_meas − b)，sign = 安装方向（Z 轴朝上 +1，朝下 −1，待装车后实测）。
 *   静止时 b ← b + α · (ω_meas − b)（指数平滑，α = dt / τ_bias，τ_bias 取 2 s：几秒就收敛，又不被单个噪声点带偏）。
 *   每一步航向增量 dθ = ω_true · dt。车在动时不更新 b。
 *   参考：任一 IMU 航迹推算教材的「零速更新（ZUPT）」思想的简化版。
 * 不依赖 HAL，电脑端有测试（tests/test_odometry.c）。
 */
#ifndef GYRO_HEADING_H
#define GYRO_HEADING_H

#include <stdbool.h>

/** 零偏学习的时间常数（s） */
#define GYRO_BIAS_TAU_S 2.0f

/** 状态 */
typedef struct
{
    float bias_rad_s; /**< 零偏估计（rad/s，传感器坐标） */
    float sign;       /**< 安装方向 +1 / −1 */
    bool learned;     /**< 至少学过 GYRO_BIAS_TAU_S 的静止数据 */
    float still_s;    /**< 累计学习时长（s） */
} gyro_heading_t;

/**
 * @brief 初始化。
 * @param g    状态
 * @param sign 安装方向：+1 = 传感器 Z 轴朝上（逆时针转为正），−1 = 朝下
 */
void gyro_heading_init(gyro_heading_t *g, float sign);

/**
 * @brief 推进一步，返回航向增量。
 * @param g      状态
 * @param w_rad  Z 轴角速度读数（rad/s，传感器坐标，未扣零偏）
 * @param dt     步长（s），> 0
 * @param still  车静止（两轮编码器这一步都没动）
 * @return 航向增量（rad，场地坐标逆时针为正）；静止时返回 0（不积分噪声）
 */
float gyro_heading_step(gyro_heading_t *g, float w_rad, float dt, bool still);

#endif /* GYRO_HEADING_H */
