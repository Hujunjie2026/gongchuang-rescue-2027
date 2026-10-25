/**
 * @file battery.c
 * @brief 电池电压测量的实现（HAL 适配层），接口说明见 battery.h；换算在 battery_calc.c。
 */
#include "battery.h"

#include "adc.h"
#include "battery_calc.h"

/** 每次测量平均几次转换：取 8 次（2 的幂）抑制电机 PWM 带来的随机噪声，耗时仍只有约 0.2 ms */
#define BATTERY_AVG_SAMPLES 8u

/** 等待一次转换完成的超时，单位 ms：一次转换约 23.4 µs（README §1.6），2 ms 足够且能发现 ADC 卡死。
 *  HAL_ADC_PollForConversion 用 HAL_GetTick 计时，1 ms 分辨率，所以至少取 2 */
#define BATTERY_CONV_TIMEOUT_MS 2u

bool battery_read(battery_reading_t *out)
{
    uint32_t sum = 0u;

    // 软件触发单次转换：每次 Start → 等转换结束 → 读结果 → Stop，循环 8 次求和
    for (uint32_t i = 0; i < BATTERY_AVG_SAMPLES; i++)
    {
        if (HAL_ADC_Start(&hadc1) != HAL_OK)
        {
            return false;
        }
        if (HAL_ADC_PollForConversion(&hadc1, BATTERY_CONV_TIMEOUT_MS) != HAL_OK)
        {
            (void)HAL_ADC_Stop(&hadc1);
            return false;
        }
        sum += HAL_ADC_GetValue(&hadc1);
        (void)HAL_ADC_Stop(&hadc1);
    }

    // 四舍五入求平均（加一半再除），再换算成电压
    out->adc_raw = (sum + BATTERY_AVG_SAMPLES / 2u) / BATTERY_AVG_SAMPLES;
    out->mv = battery_calc_mv(out->adc_raw);
    return true;
}
