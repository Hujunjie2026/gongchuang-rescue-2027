/**
 * @file sen0628.c
 * @brief SEN0628 点阵激光 I²C 驱动的实现，接口说明见 sen0628.h。
 */
#include "sen0628.h"

#include "cmsis_os.h"

/** 状态字节轮询间隔（ms）：库是 17 ms；取 2 ms 缩短读一帧的延迟，T13 实测确认 RP2040 不受影响 */
#define SEN0628_POLL_MS 2u
/** 读数据应答的等待上限（ms）：15 Hz 一帧 67 ms，取 3 帧 */
#define SEN0628_RESP_TIMEOUT_MS 200u
/** 设置模式应答的等待上限（ms）：设模式要重配 VL53L7CX，给 1 s（库的上限是 8 s，那是调试值） */
#define SEN0628_MODE_TIMEOUT_MS 1000u
/** 单步 I²C 收发超时（ms）：32 字节约 0.8 ms，留足从机拉长时钟的余量 */
#define SEN0628_XFER_TIMEOUT_MS 10u

bool sen0628_present(void)
{
    return i2c_bus_probe(I2C_BUS_2, SEN0628_I2C_ADDR);
}

/**
 * @brief 发一条命令并等应答头。
 * @param pkt        命令包
 * @param n          包长
 * @param cmd        命令码（核对应答用）
 * @param timeout_ms 等应答的上限（ms）
 * @param len        输出：应答数据长度
 * @return I2C_BUS_OK = 应答成功；设备回失败或包错 I2C_BUS_ERR；等不到 I2C_BUS_TIMEOUT；通信失败照传
 *
 * 状态字节 0xFF 表示还没准备好，每 SEN0628_POLL_MS 再读一次（库 recvPacket 的循环）。
 */
static i2c_bus_result_t command(const uint8_t *pkt, size_t n, uint8_t cmd, uint32_t timeout_ms,
                                uint16_t *len)
{
    uint8_t status = SEN0628_STATUS_BUSY;
    uint8_t tail[3];

    // 1. 发命令
    i2c_bus_result_t r = i2c_bus_write(I2C_BUS_2, SEN0628_I2C_ADDR, pkt, n, SEN0628_XFER_TIMEOUT_MS);
    if (r != I2C_BUS_OK)
    {
        return r;
    }
    // 2. 轮询状态字节，直到不是 0xFF 或超时
    uint32_t t0 = osKernelGetTickCount();
    for (;;)
    {
        r = i2c_bus_read(I2C_BUS_2, SEN0628_I2C_ADDR, &status, 1, SEN0628_XFER_TIMEOUT_MS);
        if (r != I2C_BUS_OK)
        {
            return r;
        }
        if (status != SEN0628_STATUS_BUSY)
        {
            break;
        }
        if (osKernelGetTickCount() - t0 >= timeout_ms)
        {
            return I2C_BUS_TIMEOUT;
        }
        osDelay(SEN0628_POLL_MS);
    }
    // 3. 读命令码 + 长度，核对
    r = i2c_bus_read(I2C_BUS_2, SEN0628_I2C_ADDR, tail, sizeof tail, SEN0628_XFER_TIMEOUT_MS);
    if (r != I2C_BUS_OK)
    {
        return r;
    }
    return sen0628_parse_head(status, tail, cmd, len) == SEN0628_RESP_OK ? I2C_BUS_OK : I2C_BUS_ERR;
}

/**
 * @brief 按 32 字节分块读应答数据（库 recvData 的分块）。
 * @param buf 输出
 * @param n   字节数
 * @return I2C_BUS_OK 或通信错误
 */
static i2c_bus_result_t read_chunks(uint8_t *buf, size_t n)
{
    // 每块最多 SEN0628_CHUNK 字节，块之间发 STOP（库在 ESP32 上也是这样，RP2040 两种都接受）
    for (size_t off = 0; off < n; off += SEN0628_CHUNK)
    {
        size_t k = (n - off) < SEN0628_CHUNK ? (n - off) : SEN0628_CHUNK;
        i2c_bus_result_t r = i2c_bus_read(I2C_BUS_2, SEN0628_I2C_ADDR, buf + off, k, SEN0628_XFER_TIMEOUT_MS);
        if (r != I2C_BUS_OK)
        {
            return r;
        }
    }
    return I2C_BUS_OK;
}

i2c_bus_result_t sen0628_set_8x8(void)
{
    uint8_t pkt[SEN0628_CMD_MAX];
    uint8_t data[SEN0628_DATA_MAX];
    uint16_t len = 0;
    size_t n = sen0628_build_set_mode(8, pkt);
    i2c_bus_result_t r = command(pkt, n, SEN0628_CMD_SETMODE, SEN0628_MODE_TIMEOUT_MS, &len);
    // 应答若带数据也要读走，否则下一条命令会先读到这些残留字节
    if (r == I2C_BUS_OK && len > 0u)
    {
        r = read_chunks(data, len);
    }
    return r;
}

i2c_bus_result_t sen0628_read_8x8(uint16_t mm[SEN0628_ZONES_8X8])
{
    uint8_t pkt[SEN0628_CMD_MAX];
    uint8_t data[SEN0628_DATA_MAX];
    uint16_t len = 0;
    size_t n = sen0628_build_cmd(SEN0628_CMD_ALLDATA, NULL, 0, pkt);
    i2c_bus_result_t r = command(pkt, n, SEN0628_CMD_ALLDATA, SEN0628_RESP_TIMEOUT_MS, &len);
    if (r != I2C_BUS_OK)
    {
        return r;
    }
    // 8×8 模式必须正好 128 字节；不是（例如设备被别人改成 4×4）就先把数据读走再报错
    r = read_chunks(data, len);
    if (r != I2C_BUS_OK)
    {
        return r;
    }
    if (len != SEN0628_DATA_MAX)
    {
        return I2C_BUS_ERR;
    }
    sen0628_unpack(data, SEN0628_ZONES_8X8, mm);
    return I2C_BUS_OK;
}
