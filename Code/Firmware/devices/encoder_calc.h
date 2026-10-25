/**
 * @file encoder_calc.h
 * @brief 编码器计数的纯计算：16 位计数器回绕的增量、计数增量 → 输出轴转速。不依赖 HAL，可在电脑上测试。
 *
 * 依据：
 *   - TIM3/TIM4 为 16 位计数器，编码器模式 TI1+TI2（4 倍频），ARR = 65535（Code/Firmware/README.md §1.6）。
 *   - MG370：GMR 编码器 500 ppr、减速比 1:32（Docs/datasheets/INDEX.md，产品说明手册表 5-1、5-3）。
 *     输出轴每转计数 = 500 线 × 4 倍频 × 32 = 64000。
 */
#ifndef ENCODER_CALC_H
#define ENCODER_CALC_H

#include <stdint.h>

/** 编码器每转线数（ppr），MG370 产品说明手册表 5-3 */
#define ENCODER_PPR 500
/** 编码器模式 TI1+TI2：A、B 两相的上升沿和下降沿都计数，每线 4 个计数（参考手册 §15.3.12 编码器接口模式） */
#define ENCODER_QUAD_FACTOR 4
/** 减速比，MG370 产品说明手册表 5-1 */
#define ENCODER_GEAR_RATIO 32
/** 输出轴每转的计数 = 500 × 4 × 32 = 64000 */
#define ENCODER_COUNTS_PER_REV (ENCODER_PPR * ENCODER_QUAD_FACTOR * ENCODER_GEAR_RATIO)

/**
 * @brief 两次读到的 16 位计数值之差，正确处理 0 ↔ 65535 的回绕。
 * @param now  本次读到的计数寄存器值，0..65535
 * @param prev 上次读到的计数寄存器值，0..65535
 * @return 计数增量，范围 −32768..32767；向上计数为正
 *
 * 前提：两次读取之间实际走过的计数不超过 ±32767，否则无法区分正转和反向回绕。
 * 最高转速 336 rpm 时每秒约 35.8 万个计数，所以两次读取间隔必须小于约 91 ms（encoder.c 每 1 ms 读一次）。
 * 纯函数，可重入，可在中断里调用。
 */
int32_t encoder_calc_delta(uint16_t now, uint16_t prev);

/**
 * @brief 把一段时间内的计数增量换算成输出轴转速。
 * @param delta_counts 时间窗内的计数增量（4 倍频后），有符号；|delta| ≤ 2^31−1
 * @param window_us    时间窗长度，单位 µs，> 0；传 0 返回 0（没有时间就没有转速）
 * @return 输出轴转速 × 10，单位 0.1 rpm（例如 600 表示 60.0 rpm），向零取整；符号与 delta_counts 相同
 *
 * 公式：rpm = delta / 64000 圈 ÷ (window_us / 60 000 000) 分钟 = delta × 60e6 / (64000 × window_us)，
 * 乘 10 后 = delta × 9375 / window_us（600 000 000 / 64000 = 9375，整除）。内部用 64 位运算，不会溢出。
 * 纯函数，可重入，可在中断里调用。
 */
int32_t encoder_calc_rpm_x10(int32_t delta_counts, uint32_t window_us);

#endif /* ENCODER_CALC_H */
