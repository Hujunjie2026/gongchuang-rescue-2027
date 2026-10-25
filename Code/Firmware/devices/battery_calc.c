/**
 * @file battery_calc.c
 * @brief 电池电压换算的实现，公式出处见 battery_calc.h，行为规格见 tests/test_battery_calc.c。
 */
#include "battery_calc.h"

/** ADC 参考电压 VDDA，单位 mV（核心板 AMS1117-3.3，见 battery_calc.h） */
#define BATTERY_VREF_MV 3300u
/** 分压比倒数：(R9 10k + R1 1k) / R1 1k = 11（D157B 原理图） */
#define BATTERY_DIVIDER_RATIO 11u
/** 12 位 ADC 满量程码 */
#define BATTERY_ADC_FULL_SCALE 4095u

uint32_t battery_calc_mv(uint32_t adc_raw)
{
    // 12 位 ADC 不会给出超过 4095 的值；万一出现（数据被改坏）按满量程算，同时保证下面的乘法不溢出
    if (adc_raw > BATTERY_ADC_FULL_SCALE)
    {
        adc_raw = BATTERY_ADC_FULL_SCALE;
    }
    // 先乘后除保住精度：4095 × 3300 × 11 ≈ 1.5e8，不会溢出 uint32
    return adc_raw * BATTERY_VREF_MV * BATTERY_DIVIDER_RATIO / BATTERY_ADC_FULL_SCALE;
}
