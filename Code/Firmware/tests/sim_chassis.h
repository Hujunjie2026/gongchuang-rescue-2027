/**
 * @file sim_chassis.h
 * @brief 电脑端差速底盘仿真器（测试用）：两个一阶电机 + 死区、编码器量化、差速运动学，配固件的速度环。
 *
 * 用在 test_motion_sim.c 和 test_match_sim.c。模型参数与 test_speed_sim.c 一致：电机 0.355 rpm/‰、死区 33‰
 * （T10），τ 50 ms（未实测），64000 计数/转；轮径、轮距取参数表默认值（待实测）。
 * 控制结构与固件 ctrl 任务一致：1 kHz 速度环（speed_pi），10 ms 窗口测速，运动层与里程计 100 Hz。
 */
#ifndef SIM_CHASSIS_H
#define SIM_CHASSIS_H

#include <stdint.h>

#include "odometry.h"
#include "speed_pi.h"

/** 仿真器状态 */
typedef struct
{
    double tau_s;          /**< 电机时间常数 */
    double k_rpm;          /**< 电机增益 rpm/‰ */
    double wheel_d_m;      /**< 轮径 */
    double track_m;        /**< 轮距 */
    double w_rpm[2];       /**< 两轮真实转速（rpm），0 左 1 右 */
    double pos_counts[2];  /**< 两轮编码器累计（连续值） */
    long hist[2][11];      /**< 测速窗口历史（10 ms） */
    long last_read[2];     /**< 上次交给里程计的计数 */
    speed_pi_t pi[2];      /**< 两轮速度环 */
    double x, y, th;       /**< 真实位姿（m、m、rad） */
    double t_s;            /**< 仿真时间 */
    double slip_l;         /**< 左轮打滑系数（1 = 不打滑，0 = 完全空转），用来模拟卡死 */
} sim_chassis_t;

/**
 * @brief 初始化。
 * @param s     仿真器
 * @param tau_s 电机时间常数（s）
 * @param k_rpm 电机增益（rpm/‰）
 * @param x0    起点 x
 * @param y0    起点 y
 * @param th0   起点航向
 */
void sim_init(sim_chassis_t *s, double tau_s, double k_rpm, double x0, double y0, double th0);

/**
 * @brief 推进 10 ms（内部 10 个 1 ms 速度环步）。
 * @param s       仿真器
 * @param v_l_ref 左轮目标线速度（m/s）
 * @param v_r_ref 右轮目标线速度（m/s）
 * @param dl      输出这 10 ms 左轮编码器增量
 * @param dr      输出右轮增量
 */
void sim_step_10ms(sim_chassis_t *s, double v_l_ref, double v_r_ref, int32_t *dl, int32_t *dr);

#endif /* SIM_CHASSIS_H */
