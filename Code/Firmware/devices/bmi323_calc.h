/**
 * @file bmi323_calc.h
 * @brief BMI323 Gravity 板（DFRobot SEN0692）I²C 寄存器协议的纯逻辑：组帧、解析、量程换算。模块前缀 bmi323_。
 *
 * 这块板子上有一颗中转 MCU，主控看到的不是 BMI323 原生寄存器，而是 DFRobot 自定义的寄存器表：
 * 寄存器地址 16 位、小端先发；每个寄存器 16 位小端；读 = 先写 2 字节地址，再读 N 字节（地址自动递增）。
 * 依据：DFRobot_Multi_DOF_IMU（commit d100ad40）src/DFRobot_Multi_DOF_IMU.h（REG_I2C_* 表）、
 * .cpp（readReg / writeReg、lsbToG / lsbToDps）；实测见 Docs/tests/measurement-guide.md T13。
 * 不依赖 HAL，电脑端有单元测试（tests/test_bmi323_calc.c）。
 */
#ifndef BMI323_CALC_H
#define BMI323_CALC_H

#include <stdbool.h>
#include <stdint.h>

/** 默认 I²C 地址（板上拨码可选 0x4A–0x4D，DFRobot wiki SEN0692；实测 REG_ADDR 读回 0x004A） */
#define BMI323_I2C_ADDR 0x4Au

/* ---- I²C 寄存器表（DFRobot_Multi_DOF_IMU.h REG_I2C_*） ---- */
#define BMI323_REG_VID 0x0000u       /**< 厂商号，固定 BMI323_VID */
#define BMI323_REG_PID 0x0001u       /**< 产品号：6 = 6 轴，9 = 9 轴，0x10 = 10 轴 */
#define BMI323_REG_FW 0x0002u        /**< 板载 MCU 固件版本（实测 0x1000） */
#define BMI323_REG_ADDR 0x0003u      /**< 本机 I²C 地址 */
#define BMI323_REG_MODE 0x0005u      /**< 工作模式：0 睡眠 1 低功耗 2 普通 3 高性能 */
#define BMI323_REG_ACC_RANGE 0x0006u /**< 加速度量程代码 0..3 = ±2/4/8/16 g */
#define BMI323_REG_GYR_RANGE 0x0007u /**< 角速度量程代码 0..4 = ±125/250/500/1000/2000 dps */
#define BMI323_REG_ACC_X 0x0010u     /**< 6 轴数据起点：ACC X/Y/Z、GYR X/Y/Z 共 6 个 int16 */

/** REG_VID 的固定值（库注释：0x3343 = DFRobot） */
#define BMI323_VID 0x3343u
/** 6 轴版本的产品号；产品号 ≥ 它的板子都兼容（库 begin() 的判断） */
#define BMI323_PID_6DOF 0x0006u
/** 6 轴数据字节数：6 个 int16 */
#define BMI323_DATA6_LEN 12u

/** 工作模式代码（REG_MODE） */
#define BMI323_MODE_NORMAL 2u
/** 加速度量程代码上限（3 = ±16 g） */
#define BMI323_ACC_RANGE_MAX 3u
/** 角速度量程代码上限（4 = ±2000 dps） */
#define BMI323_GYR_RANGE_MAX 4u

/** 一帧 6 轴原始数据（LSB；比例见 bmi323_acc_mg / bmi323_gyr_mdps） */
typedef struct
{
    int16_t acc[3]; /**< 加速度 X/Y/Z */
    int16_t gyr[3]; /**< 角速度 X/Y/Z */
} bmi323_raw_t;

/**
 * @brief 组「设置读地址」帧：寄存器地址小端 2 字节。
 * @param reg 寄存器地址
 * @param out 输出 2 字节
 */
void bmi323_addr_frame(uint16_t reg, uint8_t out[2]);

/**
 * @brief 组「写一个寄存器」帧：地址小端 2 字节 + 值小端 2 字节。
 * @param reg 寄存器地址
 * @param val 16 位值
 * @param out 输出 4 字节
 */
void bmi323_write_frame(uint16_t reg, uint16_t val, uint8_t out[4]);

/**
 * @brief 取小端 16 位无符号数。
 * @param b 2 字节
 * @return b[0] | b[1] << 8
 */
uint16_t bmi323_u16(const uint8_t b[2]);

/**
 * @brief 解析 12 字节 6 轴数据（从 BMI323_REG_ACC_X 开始读出）。
 * @param b   12 字节：ACC X/Y/Z、GYR X/Y/Z，各 int16 小端
 * @param out 输出
 */
void bmi323_parse6(const uint8_t b[BMI323_DATA6_LEN], bmi323_raw_t *out);

/**
 * @brief 加速度原始值换算成 mg（四舍五入）。
 * @param raw        原始 LSB
 * @param range_code 量程代码 0..3（±2/4/8/16 g）；超出按 ±16 g 处理
 * @return mg，范围 ±16000
 *
 * 公式：mg = raw × 量程(g) × 1000 / 32768（库 lsbToG：val × gRange / 32768）。
 */
int32_t bmi323_acc_mg(int16_t raw, uint8_t range_code);

/**
 * @brief 角速度原始值换算成 mdps（千分之一 °/s，四舍五入）。
 * @param raw        原始 LSB
 * @param range_code 量程代码 0..4（±125/250/500/1000/2000 dps）；超出按 ±2000 dps 处理
 * @return mdps，范围 ±2000000
 *
 * 公式：mdps = raw × 量程(dps) × 1000 / 32768（库 lsbToDps）。
 */
int32_t bmi323_gyr_mdps(int16_t raw, uint8_t range_code);

#endif /* BMI323_CALC_H */
