/**
 * @file motor_calc.h
 * @brief AT8236 电机驱动的占空比 → 两路 PWM 比较值（CCR）映射。纯函数，不依赖 HAL，可在电脑上测试。
 *
 * 依据：AT8236 芯片手册（AT8236-S409-V1.1）p.5「H 桥控制逻辑表」「功能逻辑表」：
 *   IN1 IN2 | 功能
 *   PWM  0  | 正转 PWM，快衰减（关断期 IN1=IN2=0：H 桥全关，电流经体二极管续流回电源）
 *    1  PWM | 正转 PWM，慢衰减（关断期 IN1=IN2=1：两个下管导通，电机绕组短路续流 = 刹车）
 *    0  PWM | 反转 PWM，快衰减
 *   PWM  1  | 反转 PWM，慢衰减
 *    0   0  | 滑行（持续 1 ms 以上进入休眠，p.6「休眠模式」）
 *
 * 选**慢衰减**，理由：
 *   1. 电流连续，电机平均电压 ≈ 占空比 × VM，转速与占空比基本成线性，低速段也可控，便于以后做速度闭环；
 *      快衰减在轻载、小占空比时电流断续，转速与占空比明显非线性。
 *   2. 减小占空比时电机经下管短路续流，有制动作用，减速响应快；快衰减只能靠摩擦滑行减速。
 *   3. 运行中 IN1、IN2 至少有一路为高，不会出现 IN1=IN2=0，所以不会误入休眠（休眠唤醒约需 1 ms）。
 *   4. 厂家 D157B 例程（Set_PWM：IN1 = 满占空比，IN2 = 满量程 − pwm）用的也是这种接法。
 *   代价：减速时绕组短路电流不经过 ISEN 检流电阻，不受 1.32 A 限流约束，只受芯片过流保护（6–10 A，
 *   p.4 IOCP）。MG370 电枢电阻 2.5 Ω、12 V 下反电动势最大约 11 V，短路电流峰值约 4.4 A，低于 IOCP 最小值 6 A。
 *
 * duty = 0 时两路输入都为 0（滑行），由用户需求指定；超过 1 ms 后芯片休眠，下次启动约有 1 ms 唤醒延时
 * （约 10 个 10 kHz PWM 周期），对台架和 ≥5 ms 的控制周期影响可以忽略。
 */
#ifndef MOTOR_CALC_H
#define MOTOR_CALC_H

#include <stdint.h>

/** 占空比满量程，单位 ‰：±1000 表示 IN 引脚一直输出驱动电平（全速） */
#define MOTOR_DUTY_FULL_PERMILLE 1000

/** 一个电机的两路比较值，直接写进定时器的 CCR 寄存器 */
typedef struct
{
    uint32_t in1; /**< 接 AT8236 IN1 的那一路通道的比较值，单位：定时器计数（tick） */
    uint32_t in2; /**< 接 AT8236 IN2 的那一路通道的比较值，单位：tick */
} motor_ccr_t;

/**
 * @brief 把有符号占空比换算成 IN1、IN2 两路 PWM 的比较值（慢衰减接法）。
 *
 * 定时器按 PWM 模式 1、向上计数、高电平有效配置：计数值 < CCR 时输出高电平。
 * 所以 CCR = 0 恒为低电平，CCR = period_ticks（= ARR + 1，大于 ARR）恒为高电平。
 *   duty > 0：IN1 恒高，IN2 高电平占 (1000 − duty)‰ → 驱动（IN2 低）占 duty‰ → AT8236「正向」
 *   duty < 0：IN2 恒高，IN1 高电平占 (1000 − |duty|)‰ → AT8236「反向」
 *   duty = 0：IN1 = IN2 = 0，滑行
 *
 * @param duty_permille 占空比，单位 ‰，有效范围 −1000..1000；超出部分钳位到 ±1000
 * @param period_ticks  PWM 周期，单位 tick，即 ARR + 1（本工程 TIM1 为 16800）；取值 1..1 000 000
 * @return 两路比较值，范围 0..period_ticks；不能整除时向下取整（误差 < 1 tick）
 *
 * 纯函数，可重入，可在中断里调用。
 */
motor_ccr_t motor_calc_ccr(int32_t duty_permille, uint32_t period_ticks);

#endif /* MOTOR_CALC_H */
