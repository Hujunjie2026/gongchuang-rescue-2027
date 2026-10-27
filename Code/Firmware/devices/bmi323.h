/**
 * @file bmi323.h
 * @brief BMI323 Gravity 板（DFRobot SEN0692）I²C 驱动：识别、配置量程、读 6 轴数据。模块前缀 bmi323_。
 *
 * 接线：I²C1（PB6 SCL / PB7 SDA），地址 0x4A（Docs/hardware/pinmap.md §2）；供电 3V3_SNS（GOD6，power.md §2.1）。
 * 寄存器协议与换算在 bmi323_calc.h（纯逻辑，有电脑端测试）；本文件只负责按时序收发。
 *
 * 读数据的时序（实测 2026-10-27，`i2c xfer 1 4A 1000 <delay> 12`，T13）：写 2 字节寄存器地址后，
 * 板载 MCU 才去 BMI323 取数；立刻读（0 ms）拿到的是上一次请求的旧数据，等 ≥ 1 ms 就是新数据。
 * 驱动取 osDelay(BMI323_DATA_DELAY_MS = 2)：1 kHz 节拍下实际等 1–2 ms，保证 ≥ 1 ms
 * （实测的「1 ms」是 osDelay(1)，实际 0–1 ms 也拿到了新数据，所以有余量）。DFRobot 库是 10 ms，偏保守。
 */
#ifndef BMI323_H
#define BMI323_H

#include <stdbool.h>
#include <stdint.h>

#include "bmi323_calc.h"
#include "i2c_bus.h"

/** 写寄存器地址到读数据之间的等待（ms），依据见文件头 */
#define BMI323_DATA_DELAY_MS 2u

/** 识别信息（bmi323_probe 读出） */
typedef struct
{
    uint16_t pid; /**< 产品号：6 = 6 轴 */
    uint16_t fw;  /**< 板载 MCU 固件版本 */
} bmi323_id_t;

/**
 * @brief 识别：读 VID / PID / FW，确认是 DFRobot 的 6 轴（或更多轴）板。
 * @param id 输出识别信息
 * @return I2C_BUS_OK = 识别成功；VID 或 PID 不对返回 I2C_BUS_ERR；通信失败返回对应错误
 *
 * 阻塞约 3 × 2.5 ms；只能在任务里调用（I²C1 总线锁）。
 */
i2c_bus_result_t bmi323_probe(bmi323_id_t *id);

/**
 * @brief 配置：普通模式 + 指定量程，并读回确认。
 * @param acc_code 加速度量程代码 0..BMI323_ACC_RANGE_MAX
 * @param gyr_code 角速度量程代码 0..BMI323_GYR_RANGE_MAX
 * @return I2C_BUS_OK = 全部写入且读回一致；读回不一致返回 I2C_BUS_ERR
 *
 * 每次写后等 BMI323_WRITE_SETTLE_MS 给板载 MCU 处理（库 setPressOOR 里两次写之间等 10 ms）。
 * 阻塞约 40 ms；只能在任务里调用。
 */
i2c_bus_result_t bmi323_configure(uint8_t acc_code, uint8_t gyr_code);

/**
 * @brief 读一帧 6 轴原始数据。
 * @param out 输出
 * @return I2C_BUS_OK 或通信错误
 *
 * 写地址 → 等 BMI323_DATA_DELAY_MS → 读 12 字节；阻塞约 2.6 ms。只能在任务里调用。
 */
i2c_bus_result_t bmi323_read6(bmi323_raw_t *out);

#endif /* BMI323_H */
