/**
 * @file encoder.h
 * @brief 底盘两路 MG370 GMR 编码器（500 ppr，4 倍频）：TIM3 / TIM4 硬件编码器接口。模块前缀 encoder_。
 *
 * 依据：
 *   - 接线：Docs/hardware/pinmap.md §2：编码器 A（E1A/E1B）= TIM3 PA6/PA7，编码器 B（E2A/E2B）= TIM4 PD12/PD13；
 *     信号为 5 V（D157B 板载 5V 供电），接 FT 引脚，禁止配置为模拟模式（数据手册 Table 7 注 4）。
 *   - 定时器配置（4 倍频、ARR = 65535、输入滤波 ICxF = 6）：Code/Firmware/README.md §1.6。
 *   - 换算常数（每输出轴转 64000 计数）：encoder_calc.h。
 *
 * 工作方式：TIM6 的 1 ms 时基中断调用 encoder_tick_1ms()，读 16 位计数器、处理回绕后累加到 32 位总数；
 * 最高转速下 1 ms 只走约 360 个计数，远小于 16 位回绕判别的上限 32767，任务多久读一次都不会算错。
 */
#ifndef ENCODER_H
#define ENCODER_H

#include <stdint.h>

#include "motor.h"

/**
 * @brief 启动 TIM3、TIM4 的编码器计数，并开始在时基中断里累加。
 *
 * 必须在 MX_TIM3_Init()、MX_TIM4_Init() 之后调用一次（app_start()）。
 * 启动失败（只可能是 HAL 状态不对，属于配置错误）时进入 Error_Handler()。不能在中断里调用。
 */
void encoder_init(void);

/**
 * @brief 读一个电机的编码器自上次调用以来的计数增量。
 * @param id MOTOR_A 或 MOTOR_B；其他值返回 0
 * @return 计数增量（4 倍频后），每输出轴转 64000；车向前时为正（符号由 encoder.c 的 ENCODER_x_SIGN 决定，
 *         待装车实测）。第一次调用返回 encoder_init() 以来的总增量
 *
 * **每个电机只允许一个使用者**：两个任务都调用会互相「偷走」对方的增量。目前的使用者是命令行 enc 命令，
 * 以后改为控制任务。只能在任务里调用，不能在中断里调用；耗时 < 1 µs。
 */
int32_t encoder_read_delta(motor_id_t id);

/** @brief 同时读取两路累计计数，不移动 encoder_read_delta 的读取位置。
 * @param counts 非空；按 MOTOR_A、MOTOR_B 顺序输出 32 位可回绕计数，单位为四倍频脉冲。
 * 仅在任务里调用；短暂屏蔽中断以保证两路来自同一 1 ms 更新周期。
 */
void encoder_get_totals(int32_t counts[MOTOR_COUNT]);

/**
 * @brief 1 ms 节拍：读两路 16 位计数器，把增量累加到 32 位总数。
 *
 * 只能由 TIM6 时基中断调用（Core/Src/main.c HAL_TIM_PeriodElapsedCallback 的 USER CODE 区），
 * 每 1 ms 一次，耗时约 1 µs。encoder_init() 之前被调用时什么也不做。
 */
void encoder_tick_1ms(void);

#endif /* ENCODER_H */
