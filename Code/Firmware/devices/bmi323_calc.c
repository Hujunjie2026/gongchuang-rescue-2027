/**
 * @file bmi323_calc.c
 * @brief BMI323 Gravity 板寄存器协议纯逻辑的实现，接口说明见 bmi323_calc.h。
 */
#include "bmi323_calc.h"

/** 16 位有符号数的满量程对应的 LSB 数（2^15） */
#define BMI323_HALF_SCALE 32768

/** 加速度量程代码 → 满量程（g）；库 setAccelRange 的 switch */
static const int32_t acc_range_g[BMI323_ACC_RANGE_MAX + 1u] = {2, 4, 8, 16};
/** 角速度量程代码 → 满量程（dps）；库 setGyroRange 的 switch */
static const int32_t gyr_range_dps[BMI323_GYR_RANGE_MAX + 1u] = {125, 250, 500, 1000, 2000};

void bmi323_addr_frame(uint16_t reg, uint8_t out[2])
{
    // 地址低字节先发（库 readReg：write(reg & 0xFF) 再 write(reg >> 8)）
    out[0] = (uint8_t)(reg & 0xFFu);
    out[1] = (uint8_t)(reg >> 8);
}

void bmi323_write_frame(uint16_t reg, uint16_t val, uint8_t out[4])
{
    // 地址 2 字节小端，接着值 2 字节小端（库 writeReg 把 uint16_t 按内存顺序写出，AVR/ARM 都是小端）
    bmi323_addr_frame(reg, out);
    out[2] = (uint8_t)(val & 0xFFu);
    out[3] = (uint8_t)(val >> 8);
}

uint16_t bmi323_u16(const uint8_t b[2])
{
    return (uint16_t)(b[0] | ((uint16_t)b[1] << 8));
}

void bmi323_parse6(const uint8_t b[BMI323_DATA6_LEN], bmi323_raw_t *out)
{
    // 字节 0–5 是加速度 X/Y/Z，6–11 是角速度 X/Y/Z，每个 int16 小端（库 read6AxisRawBytes 的注释）
    for (int i = 0; i < 3; i++)
    {
        out->acc[i] = (int16_t)bmi323_u16(&b[2 * i]);
        out->gyr[i] = (int16_t)bmi323_u16(&b[6 + 2 * i]);
    }
}

/**
 * @brief 有符号整数除法，结果四舍五入（远离 0 方向取半）。
 * @param num 被除数
 * @param den 除数，> 0
 * @return round(num / den)
 */
static int32_t div_round(int64_t num, int64_t den)
{
    // C 的整数除法向 0 截断；先加 / 减半个除数，就变成四舍五入
    return (int32_t)(num >= 0 ? (num + den / 2) / den : (num - den / 2) / den);
}

int32_t bmi323_acc_mg(int16_t raw, uint8_t range_code)
{
    // 量程代码越界沿用接口约定的 ±16 g；正常采集路径已校验并回读量程。
    int32_t g = acc_range_g[range_code <= BMI323_ACC_RANGE_MAX ? range_code : BMI323_ACC_RANGE_MAX];
    // mg = raw × g × 1000 / 32768；乘积最大 32768 × 16000 ≈ 5.2e8，用 64 位保险
    return div_round((int64_t)raw * g * 1000, BMI323_HALF_SCALE);
}

int32_t bmi323_gyr_mdps(int16_t raw, uint8_t range_code)
{
    int32_t dps = gyr_range_dps[range_code <= BMI323_GYR_RANGE_MAX ? range_code : BMI323_GYR_RANGE_MAX];
    // mdps = raw × dps × 1000 / 32768；乘积最大 32768 × 2e6 ≈ 6.6e10，超过 32 位，必须 64 位
    return div_round((int64_t)raw * dps * 1000, BMI323_HALF_SCALE);
}
