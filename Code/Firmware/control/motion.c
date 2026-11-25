/**
 * @file motion.c
 * @brief 运动层的实现，原理见 motion.h。
 */
#include "motion.h"

#include <math.h>

/**
 * @brief 限幅到 [−lim, lim]。
 * @param x   值
 * @param lim 上限（≥ 0）
 * @return 限幅后的值
 */
static float clamp_abs(float x, float lim)
{
    return x > lim ? lim : (x < -lim ? -lim : x);
}

void motion_trap_init(motion_trap_t *t, float target, float v_max, float a_max)
{
    t->target = target;
    // 三角形短程只加速到 sqrt(a·L)，长程受指定速度上限约束。
    float length = fabsf(target);
    t->peak = fminf(v_max, sqrtf(a_max * length));
    t->a_max = a_max;
    t->ramp_s = t->peak / a_max; // 从静止到峰速所需时间。
    t->duration_s = length > 0.0f ? length / t->peak + t->ramp_s : 0.0f;
    t->elapsed_s = 0.0f;
    t->s = 0.0f;
    t->v = 0.0f;
}

bool motion_trap_step(motion_trap_t *t, float dt)
{
    t->elapsed_s += dt;
    float time_left = t->duration_s - t->elapsed_s;
    if (time_left <= 0.0f)
    {
        t->s = t->target;
        t->v = 0.0f;
        return true;
    }

    // 分段使用速度曲线的解析积分，跨越阶段的采样也满足同一加速度约束。
    float distance, speed;
    if (t->elapsed_s < t->ramp_s)
    {
        speed = t->a_max * t->elapsed_s; // 从零均匀加速。
        distance = 0.5f * speed * t->elapsed_s;
    }
    else if (time_left < t->ramp_s)
    {
        speed = t->a_max * time_left; // 从终点向前反推制动剩余距离。
        distance = fabsf(t->target) - 0.5f * speed * time_left;
    }
    else
    {
        speed = t->peak;
        distance = speed * (t->elapsed_s - 0.5f * t->ramp_s); // 加速段的平均速度为峰速的一半。
    }
    t->s = copysignf(distance, t->target);
    t->v = copysignf(speed, t->target);
    return false;
}

void motion_init(motion_t *m, const motion_cfg_t *cfg)
{
    m->cfg = *cfg;
    motion_stop(m);
}

/**
 * @brief 开始一段（直行或转向）：记起点、清计时。
 * @param m    状态
 * @param pose 起点位姿
 * @param kind 动作
 */
static void begin(motion_t *m, pose_t pose, motion_kind_t kind)
{
    m->kind = kind;
    m->status = MOTION_RUNNING;
    m->start = pose;
    m->t_s = 0.0f;
    m->seg_started = false;
    m->phi = 0.0f;
    m->th_prev = pose.theta_rad;
}

void motion_straight(motion_t *m, pose_t pose, float dist_m)
{
    begin(m, pose, MOTION_STRAIGHT);
    motion_trap_init(&m->trap, dist_m, m->cfg.v_max, m->cfg.a_max);
}

void motion_turn(motion_t *m, pose_t pose, float angle_rad)
{
    begin(m, pose, MOTION_TURN);
    motion_trap_init(&m->trap, angle_rad, m->cfg.w_max, m->cfg.aw_max);
}

void motion_goto(motion_t *m, pose_t pose, float x_m, float y_m)
{
    begin(m, pose, MOTION_GOTO);
    m->goal_x = x_m;
    m->goal_y = y_m;
    m->goto_driving = false;
    // 第一段：转向目标方位
    float bearing = atan2f(y_m - pose.y_m, x_m - pose.x_m);
    motion_trap_init(&m->trap, odom_wrap_pi(bearing - pose.theta_rad), m->cfg.w_max, m->cfg.aw_max);
}

void motion_stop(motion_t *m)
{
    m->kind = MOTION_IDLE;
    m->status = MOTION_STOPPED;
    m->v_cmd = 0.0f;
    m->w_cmd = 0.0f;
}

/**
 * @brief 直行段的一步：距离梯形 + 距离误差补偿 + 航向保持。
 * @param m    状态
 * @param pose 当前位姿
 * @param dist 累计行驶距离
 * @param dt   步长
 * @return 这一段到位返回 true
 */
static bool step_straight(motion_t *m, pose_t pose, float dist, float dt)
{
    // 第一步记下起点距离，之后都按相对距离算
    if (!m->seg_started)
    {
        m->seg_started = true;
        m->dist0 = dist;
    }
    bool planned = motion_trap_step(&m->trap, dt);
    float s = dist - m->dist0;
    float err_s = m->trap.s - s;
    // 线速度 = 规划速度 + 位置误差补偿（限到上限）；角速度保持起点航向
    m->v_cmd = clamp_abs(m->trap.v + m->cfg.k_dist * err_s, m->cfg.v_max);
    m->w_cmd = clamp_abs(m->cfg.k_heading * odom_wrap_pi(m->start.theta_rad - pose.theta_rad), m->cfg.w_max);
    return planned && fabsf(m->trap.target - s) < m->cfg.pos_tol_m;
}

/**
 * @brief 转向段的一步：角度梯形 + 角度误差补偿。
 * @param m    状态
 * @param pose 当前位姿
 * @param dt   步长
 * @return 这一段到位返回 true
 */
static bool step_turn(motion_t *m, pose_t pose, float dt)
{
    // 已转角度累加每步的折回增量，转超过 180° 也连续
    m->phi += odom_wrap_pi(pose.theta_rad - m->th_prev);
    m->th_prev = pose.theta_rad;
    bool planned = motion_trap_step(&m->trap, dt);
    m->v_cmd = 0.0f;
    m->w_cmd = clamp_abs(m->trap.v + m->cfg.k_heading * (m->trap.s - m->phi), m->cfg.w_max);
    return planned && fabsf(m->trap.target - m->phi) < m->cfg.ang_tol_rad;
}

motion_status_t motion_step(motion_t *m, pose_t pose, float dist, float dt, float *v_l, float *v_r)
{
    // 空闲或已经结束：两轮都停
    if (m->status != MOTION_RUNNING)
    {
        m->v_cmd = 0.0f;
        m->w_cmd = 0.0f;
        *v_l = 0.0f;
        *v_r = 0.0f;
        return m->status;
    }
    // 超时：判失败并停车，交给上层（卡住、被挡）
    m->t_s += dt;
    if (m->t_s > m->cfg.timeout_s)
    {
        motion_stop(m);
        m->status = MOTION_TIMEOUT;
        *v_l = 0.0f;
        *v_r = 0.0f;
        return m->status;
    }
    // 按动作推进；到点在转向段完成后切换成直行段
    bool seg_done = false;
    switch (m->kind)
    {
    case MOTION_STRAIGHT:
        seg_done = step_straight(m, pose, dist, dt);
        break;
    case MOTION_TURN:
        seg_done = step_turn(m, pose, dt);
        break;
    case MOTION_GOTO:
        if (!m->goto_driving)
        {
            if (step_turn(m, pose, dt))
            {
                // 转向到位：从当前位置量出到目标的距离，开始直行段（保持现在的航向）
                float d = hypotf(m->goal_x - pose.x_m, m->goal_y - pose.y_m);
                m->goto_driving = true;
                m->start = pose;
                m->seg_started = false;
                motion_trap_init(&m->trap, d, m->cfg.v_max, m->cfg.a_max);
            }
        }
        else
        {
            seg_done = step_straight(m, pose, dist, dt);
        }
        break;
    default:
        break;
    }
    // 到位：停车并报告；否则把 (v, ω) 换成两轮线速度
    if (seg_done)
    {
        motion_kind_t k = m->kind;
        motion_stop(m);
        m->kind = k;
        m->status = MOTION_DONE;
    }
    float half = 0.5f * m->cfg.track_m;
    *v_l = m->v_cmd - m->w_cmd * half;
    *v_r = m->v_cmd + m->w_cmd * half;
    return m->status;
}
