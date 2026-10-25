/**
 * @file battery_calc.h
 * @brief 电池电压的纯计算：ADC 原始值 → 电池电压（mV）。不依赖 HAL，可在电脑上测试。
 *
 * 依据：D157B 原理图（2.AT8236稳压模块原理图（D157B）.pdf，A1 区）：VIN 经 R9 10k（0.1%）和 R1 1k（0.1%）
 * 分压后接 ADC 输出口，V_ADC = VIN × 1k / (10k + 1k) = VIN / 11；厂家 D157B 例程同样按 ×11 换算。
 * ADC 为 12 位、参考电压 = VDDA = 3.3 V（核心板 AMS1117-3.3），满量程码 4095。
 *   VIN = ADC × 3.3 × 11 / 4095
 * 精度：分压电阻 0.1% 可忽略；误差主要来自 3.3 V 稳压精度（AMS1117 ±1%，约 ±0.13 V @ 12 V），
 * 台架实测（Docs/tests/measurement-guide.md T10）要求与万用表相差 < 0.2 V。
 */
#ifndef BATTERY_CALC_H
#define BATTERY_CALC_H

#include <stdint.h>

/**
 * @brief 把 ADC 原始值换算成电池电压。
 * @param adc_raw ADC1 IN10 的 12 位转换结果，0..4095；超过 4095 的值按 4095 处理
 * @return 电池电压，单位 mV，0..36300；向下取整（误差 < 1 mV）
 *
 * 纯函数，可重入，可在中断里调用。
 */
uint32_t battery_calc_mv(uint32_t adc_raw);

#endif /* BATTERY_CALC_H */
