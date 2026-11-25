/**
 * @file motion.h
 * @brief 运动层（纯逻辑）：走直线定距、原地定角、到点；梯形速度规划 + 航向闭环，输出两轮目标速度。模块前缀 motion_。
 *
 * 依据：Docs/plan/system-design.md §3（航向环在速度环外层）；用户 2026-10-28 J 项。速度环在 control/speed_pi.h，
 * 位姿来自 estimation/odometry.h。不依赖 HAL，电脑端有仿真测试（tests/test_motion_sim.c）。
 *
 * 原理速读：
 *   梯形速度规划（1 维，motion_trap_*）：要走的量 L（米或弧度），速度上限 v_max、加速度上限 a_max。
 *     峰速 v_p = min(v_max, √(a_max·|L|))，加速时间 t_a = v_p/a_max，总时间 T = |L|/v_p + t_a。
 *     按已用时间对各段速度解析积分；制动距离 = a_max·(T−t)²/2。
 *     速度曲线先匀加速、再匀速、最后匀减速，到终点时速度为 0（距离短时没有匀速段，就是三角形）。
 *   走直线：沿距离做梯形规划得到 s_ref、v_ref；线速度 v = v_ref + k_s·(s_ref − s)（补位置误差）；
 *     航向保持起点航向 θ0：ω = k_θ·wrap(θ0 − θ)。
 *   原地转：对角度做梯形规划得到 φ_ref、ω_ref；ω = ω_ref + k_θ·wrap(θ0 + φ_ref − θ)，v = 0。
 *   到点：先原地转向目标点方位，再走直线到它的距离（两段式，场地上路径简单、好调）。
 *   两轮速度：v_l = v − ω·b/2，v_r = v + ω·b/2（b = 轮距）。
 *   符号：ω 逆时针为正；坐标系同 odometry.h。
 *   参考：Lynch & Park《Modern Robotics》§9.2（梯形时间律）；差速底盘逆运动学见任一移动机器人教材。
 */
#ifndef MOTION_H
#define MOTION_H

#include <stdbool.h>

#include "odometry.h"

/** 1 维梯形规划器 */
typedef struct
{
    float target; /**< 要走的总量（带符号；m 或 rad） */
    float peak;   /**< 实际峰速（m/s 或 rad/s） */
    float ramp_s, duration_s, elapsed_s; /**< 加速段时长、总时长与已用时间（秒） */
    float a_max;  /**< 加速度上限（> 0） */
    float s;      /**< 已规划到的量（与 target 同号） */
    float v;      /**< 当前规划速度（与 target 同号） */
} motion_trap_t;

/** 运动参数 */
typedef struct
{
    float v_max;      /**< 直线速度上限（m/s） */
    float a_max;      /**< 直线加速度上限（m/s²） */
    float w_max;      /**< 原地转角速度上限（rad/s） */
    float aw_max;     /**< 原地转角加速度上限（rad/s²） */
    float k_heading;  /**< 航向比例增益（1/s）：每弧度航向误差给多少 rad/s 角速度 */
    float k_dist;     /**< 距离比例增益（1/s）：每米位置误差给多少 m/s */
    float track_m;    /**< 轮距（m） */
    float pos_tol_m;  /**< 到位判据：距离误差（m） */
    float ang_tol_rad;/**< 到位判据：角度误差（rad） */
    float timeout_s;  /**< 单个动作的超时（s）：超时判失败（卡住、被挡），交给上层安全反射 */
} motion_cfg_t;

/** 动作类型 */
typedef enum
{
    MOTION_IDLE = 0, /**< 空闲：两轮目标 0 */
    MOTION_STRAIGHT, /**< 走直线定距 */
    MOTION_TURN,     /**< 原地定角 */
    MOTION_GOTO      /**< 到点（先转后走） */
} motion_kind_t;

/** 动作结果 */
typedef enum
{
    MOTION_RUNNING = 0, /**< 进行中 */
    MOTION_DONE,        /**< 到位 */
    MOTION_TIMEOUT,     /**< 超时（没到位） */
    MOTION_STOPPED      /**< 被 motion_stop 中止，或本来就空闲 */
} motion_status_t;

/** 运动层状态 */
typedef struct
{
    motion_cfg_t cfg;      /**< 参数 */
    motion_kind_t kind;    /**< 当前动作 */
    motion_status_t status;/**< 结果 */
    motion_trap_t trap;    /**< 当前段的梯形规划 */
    pose_t start;          /**< 当前段起点位姿 */
    float goal_x, goal_y;  /**< 到点的目标（m） */
    bool goto_driving;     /**< 到点：false = 转向段，true = 直行段 */
    bool seg_started;      /**< 直行段已记下起点距离 */
    float dist0;           /**< 直行段起点的累计距离（m） */
    float phi;             /**< 转向段已转角度（rad，连续累加） */
    float th_prev;         /**< 转向段上一步的航向（rad） */
    float t_s;             /**< 当前动作已用时间（s） */
    float v_cmd;           /**< 最近一步输出的线速度（m/s） */
    float w_cmd;           /**< 最近一步输出的角速度（rad/s） */
} motion_t;

/**
 * @brief 梯形规划器初始化。
 * @param t      规划器
 * @param target 总量（带符号）
 * @param v_max  速度上限（> 0）
 * @param a_max  加速度上限（> 0）
 */
void motion_trap_init(motion_trap_t *t, float target, float v_max, float a_max);

/**
 * @brief 梯形规划推进一步。
 * @param t  规划器
 * @param dt 步长（s）
 * @return 规划已经走完（到达 target 且速度为 0）返回 true
 */
bool motion_trap_step(motion_trap_t *t, float dt);

/**
 * @brief 初始化运动层（空闲）。
 * @param m   状态
 * @param cfg 参数
 */
void motion_init(motion_t *m, const motion_cfg_t *cfg);

/** @brief 开始走直线。@param m 状态 @param pose 当前位姿 @param dist_m 距离（m，负数后退） */
void motion_straight(motion_t *m, pose_t pose, float dist_m);

/** @brief 开始原地转。@param m 状态 @param pose 当前位姿 @param angle_rad 转角（rad，逆时针为正） */
void motion_turn(motion_t *m, pose_t pose, float angle_rad);

/** @brief 开始到点。@param m 状态 @param pose 当前位姿 @param x_m 目标 x @param y_m 目标 y */
void motion_goto(motion_t *m, pose_t pose, float x_m, float y_m);

/** @brief 中止当前动作（两轮目标立即为 0）。@param m 状态 */
void motion_stop(motion_t *m);

/**
 * @brief 推进一步。
 * @param m    状态
 * @param pose 当前位姿（odometry）
 * @param dist 当前累计行驶距离（odom_t.dist_m，直行段用它比位置更稳）
 * @param dt   步长（s）
 * @param v_l  输出左轮目标线速度（m/s）
 * @param v_r  输出右轮目标线速度（m/s）
 * @return 当前状态（RUNNING / DONE / TIMEOUT / STOPPED）
 *
 * 纯计算；在控制任务里按固定周期（100 Hz）调用。
 */
motion_status_t motion_step(motion_t *m, pose_t pose, float dist, float dt, float *v_l, float *v_r);

#endif /* MOTION_H */
