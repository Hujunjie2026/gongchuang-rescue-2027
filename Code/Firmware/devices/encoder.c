/**
 * @file encoder.c
 * @brief 编码器驱动的实现（HAL 适配层），接口说明见 encoder.h；回绕增量与转速换算在 encoder_calc.c。
 *
 * 数据流：TIM3/TIM4 CNT（16 位）→ encoder_tick_1ms（中断，处理回绕）→ encoder_total（32 位）
 *        → encoder_read_delta（任务，与上次读到的总数相减）。
 * 32 位总数会回绕（最高转速下约 100 分钟一次），所以两边都用无符号加减，回绕后差值仍然正确。
 *
 * 输入滤波 ICxF = 6 的推算（.ioc 里 TIM3/TIM4 IC1Filter = IC2Filter = 6，README §1.6 同）：
 *   最小边沿间隔：空载最高 300 + 36 = 336 rpm（MG370 产品说明手册表 5-1）× 减速比 32 = 10752 rpm
 *     = 179.2 r/s，× 500 ppr（表 5-3）≈ 89.6 kHz/相，周期 11.2 µs；A、B 两相共 4 个边沿 → 约 2.8 µs。
 *   滤波延迟：TIM3/TIM4 时钟 84 MHz，CKD = 1 分频 → fDTS = 84 MHz。ICxF = 0110 表示采样频率 fDTS/4
 *     = 21 MHz、连续 N = 6 次相同才确认电平（参考手册中文版 §15.4.7 TIMx_CCMR1，p.434），
 *     延迟 6 ÷ 21 MHz ≈ 0.29 µs，约为 2.8 µs 的 1/10。
 *   取舍：比 0.29 µs 短的毛刺（电机 PWM 开关沿耦合到杜邦线上的干扰）被滤掉；正常边沿离滤波延迟还有
 *     约 10 倍余量，最高转速、两相相位不均时也不会丢计数。档位再往上，余量随之变小。
 */
#include "encoder.h"
#include "sample_log.h"
#include "time_us.h"

#include <stdbool.h>

#include "encoder_calc.h"
#include "main.h"
#include "tim.h"

/** 编码器 A 的计数符号：+1 表示 TIM3 向上计数为正。
 *  待核实：装车后按 T10 实测，改成让车向前时为正（左右电机镜像安装，通常有一侧要取 −1） */
#define ENCODER_A_SIGN (+1)
/** 编码器 B 的计数符号，含义同 ENCODER_A_SIGN。待核实：装车后实测 */
#define ENCODER_B_SIGN (+1)

/** 每个电机的计数符号，按 motor_id_t 索引 */
static const int32_t encoder_sign[MOTOR_COUNT] = {ENCODER_A_SIGN, ENCODER_B_SIGN};

/** 每个电机对应的定时器：电机 A = E1 = TIM3，电机 B = E2 = TIM4（pinmap.md §2） */
static TIM_TypeDef *const encoder_tim[MOTOR_COUNT] = {TIM3, TIM4};

/** 中断里上一次读到的 16 位计数值 */
static uint16_t encoder_last_cnt[MOTOR_COUNT];
/** 累计计数（已乘符号）：中断里写、任务里读；Cortex-M4 上 32 位对齐读写是原子的，所以不用加锁 */
static volatile uint32_t encoder_total[MOTOR_COUNT];
/** 任务上一次 encoder_read_delta() 时看到的累计计数，只有读取任务访问 */
static uint32_t encoder_last_read[MOTOR_COUNT];
/** encoder_init() 完成后置 true；在此之前时基中断不能访问 TIM3/TIM4（时钟可能还没开） */
static volatile bool encoder_ready;

void encoder_init(void)
{
    // TIM_CHANNEL_ALL：同时使能 CH1、CH2 的捕获和计数器，编码器模式下两路都要开
    if (HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL) != HAL_OK ||
        HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL) != HAL_OK)
    {
        Error_Handler();
    }

    // 关中断设置初值再置 ready：时基中断看到 ready 时，last_cnt 一定已经是当前计数值，
    // 否则第一次 tick 会把上电以来的随机计数当成增量
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    for (unsigned i = 0; i < MOTOR_COUNT; i++)
    {
        encoder_last_cnt[i] = (uint16_t)encoder_tim[i]->CNT;
        encoder_total[i] = 0u;
        encoder_last_read[i] = 0u;
    }
    encoder_ready = true;
    __set_PRIMASK(primask);
}

int32_t encoder_read_delta(motor_id_t id)
{
    if ((unsigned)id >= MOTOR_COUNT)
    {
        return 0;
    }
    // 一次原子读取总数；与上次的差按无符号相减，再解释成有符号（GCC 规定按补码位模式转换），跨 32 位回绕也正确
    uint32_t total = encoder_total[id];
    uint32_t diff = total - encoder_last_read[id];
    encoder_last_read[id] = total;
    return (int32_t)diff;
}

void encoder_get_totals(int32_t counts[MOTOR_COUNT])
{
    // 同一节拍的两轮计数必须成对读取；保留调用者先前的中断屏蔽状态。
    uint32_t primask = __get_PRIMASK();
    __disable_irq(); // 防止 TIM6 在两次读取之间更新。
    counts[MOTOR_A] = (int32_t)encoder_total[MOTOR_A];
    counts[MOTOR_B] = (int32_t)encoder_total[MOTOR_B];
    __set_PRIMASK(primask); // 只恢复先前状态，不无条件开中断。
}

void encoder_tick_1ms(void)
{
    if (!encoder_ready)
    {
        return;
    }
    for (unsigned i = 0; i < MOTOR_COUNT; i++)
    {
        // CNT 寄存器 32 位宽，TIM3/TIM4 只用低 16 位
        uint16_t cnt = (uint16_t)encoder_tim[i]->CNT;
        int32_t delta = encoder_calc_delta(cnt, encoder_last_cnt[i]) * encoder_sign[i];
        encoder_last_cnt[i] = cnt;
        // 无符号累加：总数回绕时行为有定义（有符号溢出是未定义行为）
        encoder_total[i] += (uint32_t)delta;
    }
    // 记录本次 1 ms 配对计数；中断只做有界内存复制，不调用 RTOS 和 Flash。
    const uint32_t counts[2] = {encoder_total[MOTOR_A], encoder_total[MOTOR_B]};
    sample_log_capture(SAMPLE_ENCODER, time_us(), counts, sizeof counts);
}
