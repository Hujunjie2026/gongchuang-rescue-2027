/**
 * @file sen0628.h
 * @brief SEN0628 点阵激光（VL53L7CX + RP2040 中转）I²C 驱动：在线检测、设 8×8 模式、读全部测点。模块前缀 sen0628_。
 *
 * 接线：I²C2（PB10 SCL / PB11 SDA）独占，地址 0x33（Docs/hardware/pinmap.md §2）；供电 3V3_SNS（GOD6）。
 * 包协议在 sen0628_calc.h（纯逻辑，有电脑端测试）；本文件负责「发命令 → 轮询状态 → 分块读」的时序。
 * 依据：DFRobot_MatrixLidar（commit 058db6ca）DFRobot_MatrixLidar.cpp recvPacket / sendPacket / recvData。
 */
#ifndef SEN0628_H
#define SEN0628_H

#include <stdint.h>

#include "i2c_bus.h"
#include "sen0628_calc.h"

/** 设置模式成功后要等多久才能读数（ms）：库 setRangingMode 成功后 delay(5000)，原因库里没写，待核实是否可缩短 */
#define SEN0628_MODE_SETTLE_MS 5000u

/**
 * @brief 在线检测：发一次零字节写（只发地址，看有没有应答）。
 * @return true = 有应答
 *
 * 库 init() 用 beginTransmission/endTransmission 做同样的事。阻塞 < 1 ms，只能在任务里调用。
 */
bool sen0628_present(void);

/**
 * @brief 设置 8×8 测距模式并等应答（不包含之后的 SEN0628_MODE_SETTLE_MS 等待，由调用方安排）。
 * @return I2C_BUS_OK = 设备回「成功」；回「失败」或包错返回 I2C_BUS_ERR；超时 I2C_BUS_TIMEOUT
 *
 * 阻塞到应答（RP2040 一般几十 ms 内回，最长等 SEN0628_RESP_TIMEOUT_MS）。只能在任务里调用。
 */
i2c_bus_result_t sen0628_set_8x8(void);

/**
 * @brief 读一帧 8×8 距离。
 * @param mm 输出 64 个距离（mm），行优先：mm[行 × 8 + 列]
 * @return I2C_BUS_OK；应答长度不是 128 字节、回「失败」或包错返回 I2C_BUS_ERR；等不到应答 I2C_BUS_TIMEOUT
 *
 * 发 ALLData → 轮询状态字节直到不是 0xFF → 读命令码和长度 → 按 32 字节分块读 128 字节。
 * 128 字节在 400 kHz 下约 3 ms，加上等 RP2040 准备数据的时间。只能在任务里调用。
 */
i2c_bus_result_t sen0628_read_8x8(uint16_t mm[SEN0628_ZONES_8X8]);

#endif /* SEN0628_H */
