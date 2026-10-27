/**
 * @file bmi323.c
 * @brief BMI323 Gravity 板 I²C 驱动的实现，接口说明见 bmi323.h。
 */
#include "bmi323.h"

#include "cmsis_os.h"

/** 写配置寄存器后的等待（ms）：库 setPressOOR 两次写之间 delay(10) */
#define BMI323_WRITE_SETTLE_MS 10u
/** 单步 I²C 收发超时（ms）：最长 12 字节约 0.4 ms，从机拉长时钟再留足余量 */
#define BMI323_XFER_TIMEOUT_MS 5u

/**
 * @brief 读一个 16 位寄存器（写地址 → 等 → 读 2 字节）。
 * @param reg 寄存器地址
 * @param val 输出值
 * @return I2C_BUS_OK 或通信错误
 */
static i2c_bus_result_t read_reg(uint16_t reg, uint16_t *val)
{
    uint8_t a[2];
    uint8_t b[2];
    bmi323_addr_frame(reg, a);
    i2c_bus_result_t r = i2c_bus_write(I2C_BUS_1, BMI323_I2C_ADDR, a, sizeof a, BMI323_XFER_TIMEOUT_MS);
    if (r != I2C_BUS_OK)
    {
        return r;
    }
    // 板载 MCU 收到地址后才准备数据，见 bmi323.h 文件头
    osDelay(BMI323_DATA_DELAY_MS);
    r = i2c_bus_read(I2C_BUS_1, BMI323_I2C_ADDR, b, sizeof b, BMI323_XFER_TIMEOUT_MS);
    if (r == I2C_BUS_OK)
    {
        *val = bmi323_u16(b);
    }
    return r;
}

/**
 * @brief 写一个 16 位寄存器，等板载 MCU 处理后读回比较。
 * @param reg 寄存器地址
 * @param val 要写的值
 * @return I2C_BUS_OK = 读回一致；不一致 I2C_BUS_ERR；通信失败返回对应错误
 */
static i2c_bus_result_t write_verify(uint16_t reg, uint16_t val)
{
    uint8_t f[4];
    uint16_t back = 0;
    bmi323_write_frame(reg, val, f);
    i2c_bus_result_t r = i2c_bus_write(I2C_BUS_1, BMI323_I2C_ADDR, f, sizeof f, BMI323_XFER_TIMEOUT_MS);
    if (r != I2C_BUS_OK)
    {
        return r;
    }
    osDelay(BMI323_WRITE_SETTLE_MS);
    r = read_reg(reg, &back);
    if (r != I2C_BUS_OK)
    {
        return r;
    }
    return back == val ? I2C_BUS_OK : I2C_BUS_ERR;
}

i2c_bus_result_t bmi323_probe(bmi323_id_t *id)
{
    uint16_t vid = 0;
    // VID 必须是 DFRobot 的 0x3343，PID ≥ 6（6 轴及以上都兼容，库 begin() 同样判断）
    i2c_bus_result_t r = read_reg(BMI323_REG_VID, &vid);
    if (r == I2C_BUS_OK)
    {
        r = read_reg(BMI323_REG_PID, &id->pid);
    }
    if (r == I2C_BUS_OK)
    {
        r = read_reg(BMI323_REG_FW, &id->fw);
    }
    if (r == I2C_BUS_OK && (vid != BMI323_VID || id->pid < BMI323_PID_6DOF))
    {
        r = I2C_BUS_ERR;
    }
    return r;
}

i2c_bus_result_t bmi323_configure(uint8_t acc_code, uint8_t gyr_code)
{
    if (acc_code > BMI323_ACC_RANGE_MAX || gyr_code > BMI323_GYR_RANGE_MAX)
    {
        return I2C_BUS_BAD_ARG;
    }
    // 依次：普通模式 → 加速度量程 → 角速度量程（库例程 IMU_6DOF 的顺序）
    i2c_bus_result_t r = write_verify(BMI323_REG_MODE, BMI323_MODE_NORMAL);
    if (r == I2C_BUS_OK)
    {
        r = write_verify(BMI323_REG_ACC_RANGE, acc_code);
    }
    if (r == I2C_BUS_OK)
    {
        r = write_verify(BMI323_REG_GYR_RANGE, gyr_code);
    }
    return r;
}

i2c_bus_result_t bmi323_read6(bmi323_raw_t *out)
{
    uint8_t a[2];
    uint8_t b[BMI323_DATA6_LEN];
    // 从 ACC_X 开始连读 6 个寄存器（地址自动递增）
    bmi323_addr_frame(BMI323_REG_ACC_X, a);
    i2c_bus_result_t r = i2c_bus_write(I2C_BUS_1, BMI323_I2C_ADDR, a, sizeof a, BMI323_XFER_TIMEOUT_MS);
    if (r != I2C_BUS_OK)
    {
        return r;
    }
    osDelay(BMI323_DATA_DELAY_MS);
    r = i2c_bus_read(I2C_BUS_1, BMI323_I2C_ADDR, b, sizeof b, BMI323_XFER_TIMEOUT_MS);
    if (r == I2C_BUS_OK)
    {
        bmi323_parse6(b, out);
    }
    return r;
}
