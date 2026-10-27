/**
 * @file battery.h
 * @brief 电池电压测量：D157B 模块的分压输出（VIN/11）→ PC0 → ADC1_IN10。模块前缀 battery_。
 *
 * 依据：Docs/hardware/pinmap.md §2「电池电压 ADC1_IN10 PC0」；ADC 配置（12 位、软件触发单次、轮询、
 * 采样 480 周期、不用 DMA）见 Code/Firmware/README.md §1.6；换算公式和出处见 battery_calc.h。
 */
#ifndef BATTERY_H
#define BATTERY_H

#include <stdbool.h>
#include <stdint.h>

/** 一次电池电压测量的结果 */
typedef struct
{
    uint32_t adc_raw; /**< 多次转换的平均原始码值，0..4095（台架标定时用来对照万用表） */
    uint32_t mv;      /**< 换算后的电池电压，单位 mV */
} battery_reading_t;

/**
 * @brief 创建 ADC1 的互斥锁。
 *
 * 在 osKernelInitialize() 之后、第一次 battery_read() 之前调用一次（app_start() 里）。不能在中断里调用。
 * 创建失败（堆不够）进入 Error_Handler()。
 */
void battery_init(void);

/**
 * @brief 测一次电池电压：连续转换 8 次取平均，再换算成 mV。
 * @param out 结果；失败时内容无意义
 * @return 成功返回 true；ADC 启动失败或转换超时（每次 2 ms）返回 false
 *
 * 阻塞约 0.2 ms（8 × 23.4 µs）。只能在任务里调用，不能在中断里调用；
 * ADC1 有互斥锁，多个任务可以同时调用（命令行 bat 命令、telemetry 任务）。
 */
bool battery_read(battery_reading_t *out);

#endif /* BATTERY_H */
