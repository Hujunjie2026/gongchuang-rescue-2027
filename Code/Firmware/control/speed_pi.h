/**
 * @file speed_pi.h
 * @brief 电机速度环（纯逻辑）：增量式 PI + 前馈，输出限幅自带抗积分饱和。模块前缀 speed_pi_。
 *
 * 依据：Docs/plan/system-design.md §3（速度环 1 kHz 增量式 PID，航向环在外层）、§10（ctrl 任务 1 kHz）；
 * 电机静态特性来自 T10（转速 ≈ 0.355 rpm/‰ ×（占空比 − 约 33‰），12.5 V，Docs/tests/measurement-guide.md）；
 * 增益由电脑端仿真选出（tests/test_speed_sim.c，记录见 measurement-guide.md T11 仿真一节）。
 * 不依赖 HAL，电脑端有测试。
 *
 * 原理速读：
 *   目标转速 r（rpm），测得转速 y（rpm），误差 e = r − y。输出占空比 u（‰）由两部分组成：
 *     前馈 u_ff = sign(r)·u0 + kff·r ：按电机静态特性「要转 r 大概需要多少占空比」直接给出，
 *       u0 抵消静摩擦（死区），kff ≈ 1 / 电机增益；它不依赖测量，响应快，但电压、负载变了会有偏差。
 *     反馈 u_fb：增量式 PI，每个周期 T 只算「这一拍要改多少」：
 *       Δu_fb = kp·(e_k − e_{k−1}) + ki·T·e_k
 *       kp 管「误差变化就立刻跟着改」，ki 管「误差一直在就慢慢加」，把前馈的偏差补干净。
 *   u = u_ff + u_fb，限幅到 ±u_max。限幅时把 u_fb 也截到 [−u_max − u_ff, u_max − u_ff]：
 *     输出已经顶到头时反馈量不再继续累加（抗积分饱和），目标回落后能立刻退出饱和。
 *   符号：kp 单位 ‰/rpm，ki 单位 ‰/(rpm·s)，kff 单位 ‰/rpm，u0、u_max 单位 ‰。
 *   参考：Åström & Murray, Feedback Systems, 2nd ed., §11.3（PID 实现、抗饱和）；增量式 PID 见任一嵌入式控制教材。
 */
#ifndef SPEED_PI_H
#define SPEED_PI_H

/** 增益与限幅 */
typedef struct
{
    float kp;    /**< 比例增益，‰/rpm */
    float ki;    /**< 积分增益，‰/(rpm·s) */
    float kff;   /**< 前馈斜率，‰/rpm（≈ 1 / 电机增益） */
    float u0;    /**< 前馈起步量（静摩擦），‰；目标为 0 时不加 */
    float u_max; /**< 输出限幅，‰，> 0 */
    float dt;    /**< 控制周期，s（1 kHz = 0.001） */
} speed_pi_cfg_t;

/** 运行状态 */
typedef struct
{
    speed_pi_cfg_t cfg; /**< 增益（speed_pi_init 拷贝进来，运行中可直接改） */
    float u_fb;         /**< 反馈部分的累计输出，‰ */
    float e_prev;       /**< 上一拍误差，rpm */
} speed_pi_t;

/**
 * @brief 初始化：拷贝增益，清零状态。
 * @param s   状态
 * @param cfg 增益与限幅
 */
void speed_pi_init(speed_pi_t *s, const speed_pi_cfg_t *cfg);

/**
 * @brief 清零状态（停车、模式切换后重新开始用）。
 * @param s 状态
 */
void speed_pi_reset(speed_pi_t *s);

/**
 * @brief 算一拍。
 * @param s   状态
 * @param ref 目标转速，rpm
 * @param y   测得转速，rpm
 * @return 占空比，‰，范围 ±cfg.u_max
 *
 * 纯计算，约 20 条浮点指令；在 1 kHz 控制任务里调用，同一个状态不能被多个任务同时用。
 */
float speed_pi_step(speed_pi_t *s, float ref, float y);

#endif /* SPEED_PI_H */
