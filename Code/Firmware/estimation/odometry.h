/**
 * @file odometry.h
 * @brief 里程计（纯逻辑）：两轮编码器增量 + 航向增量 → 场地坐标 x、y、θ。模块前缀 odom_。
 *
 * 依据：Docs/plan/system-design.md §5（定位：编码器 + 航向，EKF 以后再融合视觉地标）；用户 2026-10-28 I 项：
 * 航向来源优先级 HWT101 > BMI323 Z 轴积分 > 编码器差速，现阶段用 BMI323，HWT101 到货后直接切换。
 * 不依赖 HAL，电脑端有测试（tests/test_odometry.c）。
 *
 * 原理速读（差速底盘航迹推算）：
 *   每一步两轮走过的弧长 dl、dr（m）= 编码器增量 / 每转计数 × π × 轮径。
 *   车体中心走过 ds = (dl + dr) / 2。
 *   航向增量 dθ：有外部航向（陀螺）时用它；没有时用编码器差速 dθ = (dr − dl) / 轮距（打滑时会偏）。
 *   位置用这一步的「中点航向」累加（比用起点航向少一阶误差）：
 *     x += ds · cos(θ + dθ/2)，y += ds · sin(θ + dθ/2)，θ += dθ（再折回 (−π, π]）。
 *   坐标系：场地坐标，x 向前（出发时车头方向）为正，y 向左为正，θ 逆时针为正（右手系，俯视）。
 *   参考：Siegwart & Nourbakhsh《Introduction to Autonomous Mobile Robots》§5.2.4（差速里程计）。
 */
#ifndef ODOMETRY_H
#define ODOMETRY_H

#include <stdbool.h>
#include <stdint.h>

/** 航向来源（优先级从高到低） */
typedef enum
{
    HEADING_SRC_HWT101 = 0, /**< HWT101 航向陀螺（到货后） */
    HEADING_SRC_IMU,        /**< BMI323 Z 轴角速度积分 */
    HEADING_SRC_ENCODER     /**< 编码器差速（兜底） */
} heading_src_t;

/** 几何参数 */
typedef struct
{
    float wheel_diam_m;    /**< 轮径（m），待实测 */
    float track_m;         /**< 轮距：两轮接地点间距（m），待实测 */
    float counts_per_rev;  /**< 输出轴每转编码器计数（64000，encoder_calc.h） */
} odom_cfg_t;

/** 位姿 */
typedef struct
{
    float x_m;       /**< x（m） */
    float y_m;       /**< y（m） */
    float theta_rad; /**< 航向（rad），(−π, π] */
} pose_t;

/** 里程计状态 */
typedef struct
{
    odom_cfg_t cfg;      /**< 几何参数 */
    pose_t pose;         /**< 当前位姿 */
    float dist_m;        /**< 累计行驶距离（两轮平均，带符号），给运动层判断「走了多远」 */
    heading_src_t src;   /**< 最近一步用的航向来源 */
} odom_t;

/**
 * @brief 选航向来源：HWT101 可用就用它，否则 IMU，都不可用用编码器。
 * @param hwt_ok HWT101 数据新鲜
 * @param imu_ok IMU 数据新鲜
 * @return 来源
 */
heading_src_t odom_pick_source(bool hwt_ok, bool imu_ok);

/**
 * @brief 初始化。
 * @param o     状态
 * @param cfg   几何参数（轮径、轮距、每转计数都必须 > 0）
 * @param start 起始位姿
 */
void odom_init(odom_t *o, const odom_cfg_t *cfg, pose_t start);

/**
 * @brief 推进一步。
 * @param o            状态
 * @param dl_counts    左轮编码器增量（车向前为正）
 * @param dr_counts    右轮编码器增量
 * @param src          这一步的航向来源（odom_pick_source 的结果）
 * @param dtheta_ext   外部航向增量（rad，逆时针为正）；src 为 HEADING_SRC_ENCODER 时忽略
 *
 * 纯计算，约 30 条浮点指令；在 est 任务里按固定周期调用。
 */
void odom_step(odom_t *o, int32_t dl_counts, int32_t dr_counts, heading_src_t src, float dtheta_ext);

/**
 * @brief 把角度折回 (−π, π]。
 * @param a 角度（rad）
 * @return 折回后的角度
 */
float odom_wrap_pi(float a);

#endif /* ODOMETRY_H */
