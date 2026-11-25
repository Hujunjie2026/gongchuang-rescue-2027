/**
 * @file battery.c
 * @brief 电池电压测量的实现（HAL 适配层），接口说明见 battery.h；换算在 battery_calc.c。
 */
#include "battery.h"
#include "sample_log.h"
#include "time_us.h"

#include "adc.h"
#include "battery_calc.h"
#include "cmsis_os.h"
#include "main.h"

/** 每次测量平均几次转换：取 8 次（2 的幂）抑制电机 PWM 带来的随机噪声，耗时仍只有约 0.2 ms */
#define BATTERY_AVG_SAMPLES 8u

/** 等待一次转换完成的超时，单位 ms：一次转换约 23.4 µs（README §1.6），2 ms 足够且能发现 ADC 卡死。
 *  HAL_ADC_PollForConversion 用 HAL_GetTick 计时，1 ms 分辨率，所以至少取 2 */
#define BATTERY_CONV_TIMEOUT_MS 2u

/** ADC1 的互斥锁：命令行和 telemetry 任务都会测电池电压，HAL 的 ADC 句柄不能被两个任务同时用 */
static osMutexId_t adc_mutex;
static const osMutexAttr_t adc_mutex_attr = {
    .name = "adc1",
    .attr_bits = osMutexPrioInherit, // 优先级继承，避免低优先级任务持锁时挡住高优先级任务
};

void battery_init(void)
{
    adc_mutex = osMutexNew(&adc_mutex_attr);
    // 锁建不出来只可能是堆不够，属于配置错误：停机，不让两个任务无锁共用 ADC
    if (adc_mutex == NULL)
    {
        Error_Handler();
    }
}

/**
 * @brief 实际测量（调用方已持锁）。
 * @param out 结果
 * @return 成功返回 true
 */
static bool read_locked(battery_reading_t *out)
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
        uint16_t raw = (uint16_t)HAL_ADC_GetValue(&hadc1);
        sum += raw;
        (void)HAL_ADC_Stop(&hadc1);
        // 每个转换都有独立读完时标；即使下一次转换失败，已经取得的原码也能复盘。
        sample_log_capture(SAMPLE_ADC, time_us(), &raw, sizeof raw);
    }

    // 四舍五入求平均（加一半再除），再换算成电压
    out->adc_raw = (sum + BATTERY_AVG_SAMPLES / 2u) / BATTERY_AVG_SAMPLES;
    out->mv = battery_calc_mv(out->adc_raw);
    _Static_assert(sizeof *out == 8u, "ADC average and millivolts");
    sample_log_capture(SAMPLE_BATTERY, time_us(), out, sizeof *out);
    return true;
}

bool battery_read(battery_reading_t *out)
{
    // 整个 8 次转换都在锁内，两次测量不会交错
    osMutexAcquire(adc_mutex, osWaitForever);
    bool ok = read_locked(out);
    osMutexRelease(adc_mutex);
    return ok;
}
