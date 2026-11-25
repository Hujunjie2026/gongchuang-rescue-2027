/**
 * @file sen0628.c
 * @brief SEN0628 点阵激光 I²C 驱动的实现，接口说明见 sen0628.h。
 */
#include "sen0628.h"

#include "cmsis_os2.h"

/** 状态字节轮询间隔（ms）：与库一致取 17 ms（2026-10-28 试过 2 ms，问题后来查明是 I²C 速率，轮询间隔不影响；按库取值更稳妥） */
#define SEN0628_POLL_MS 17u
/** 读数据应答的等待上限（ms）：15 Hz 一帧 67 ms，取 3 帧（100 kHz 下实测最长 29.967 ms，T13-B） */
#define SEN0628_RESP_TIMEOUT_MS 200u
/** 设置模式应答的等待上限（ms）：设模式要重配 VL53L7CX，给 1 s（库的上限是 8 s，那是调试值） */
#define SEN0628_MODE_TIMEOUT_MS 1000u
/** 单步 I²C 收发超时（ms）：32 字节 100 kHz 约 3 ms，留足从机拉长时钟的余量 */
#define SEN0628_XFER_TIMEOUT_MS 10u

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

/**
 * @brief 发一条命令并收完整应答；仅供采集任务独占总线时调用。
 * @param pkt        命令包
 * @param n          包长
 * @param cmd        命令码（核对应答用）
 * @param timeout_ms 等应答的上限（ms）
 * @param data       接收载荷，容量 SEN0628_DATA_MAX 字节
 * @param len        输出：应答数据长度（字节），仅成功时使用
 * @return I2C_BUS_OK = 应答成功；设备回失败或包错 I2C_BUS_ERR；等不到 I2C_BUS_TIMEOUT；通信失败照传
 *
 * 只在 0x53 / 0x63 后读应答头；其余单字节在同一超时窗口内轮询（库 recvPacket）。
 */
static i2c_bus_result_t command(const uint8_t *pkt, size_t n, uint8_t cmd, uint32_t timeout_ms,
                                uint8_t *data, uint16_t *len)
{
    uint8_t status = SEN0628_STATUS_BUSY;
    uint8_t tail[3];

    // 1. 发命令
    i2c_bus_result_t r = i2c_bus_write(I2C_BUS_2, SEN0628_I2C_ADDR, pkt, n, SEN0628_XFER_TIMEOUT_MS);
    if (r != I2C_BUS_OK)
    {
        return r;
    }
    // 2. 轮询到成功或失败状态；若把其他字节当成包头，会吞掉随后真正的状态字节。
    uint32_t t0 = osKernelGetTickCount();
    for (;;)
    {
        r = i2c_bus_read(I2C_BUS_2, SEN0628_I2C_ADDR, &status, 1, SEN0628_XFER_TIMEOUT_MS);
        if (r != I2C_BUS_OK)
        {
            return r;
        }
        if (status == SEN0628_STATUS_OK || status == SEN0628_STATUS_FAIL)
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
    sen0628_resp_t head = sen0628_parse_head(status, tail, cmd, len);
    if (head == SEN0628_RESP_BAD)
    {
        return I2C_BUS_ERR; // 长度或命令不可信，不能按该长度继续读。
    }
    // 厂家 recvPacket 对成功、失败均读完整载荷；失败时首字节是设备错误码。
    r = read_chunks(data, *len);
    if (r != I2C_BUS_OK)
    {
        return r;
    }
    return head == SEN0628_RESP_OK ? I2C_BUS_OK : I2C_BUS_ERR;
}

i2c_bus_result_t sen0628_set_8x8(void)
{
    uint8_t pkt[SEN0628_CMD_MAX];
    uint8_t data[SEN0628_DATA_MAX];
    uint16_t len = 0;
    size_t n = sen0628_build_set_mode(8, pkt);
    return command(pkt, n, SEN0628_CMD_SETMODE, SEN0628_MODE_TIMEOUT_MS, data, &len);
}

i2c_bus_result_t sen0628_read_8x8(uint16_t mm[SEN0628_ZONES_8X8])
{
    uint8_t pkt[SEN0628_CMD_MAX];
    uint8_t data[SEN0628_DATA_MAX];
    uint16_t len = 0;
    size_t n = sen0628_build_cmd(SEN0628_CMD_ALLDATA, NULL, 0, pkt);
    i2c_bus_result_t r = command(pkt, n, SEN0628_CMD_ALLDATA, SEN0628_RESP_TIMEOUT_MS, data, &len);
    if (r != I2C_BUS_OK)
    {
        return r;
    }
    // 仅完整的 64 点应答可发布，其余合法长度的载荷已读走。
    if (len != SEN0628_DATA_MAX)
    {
        return I2C_BUS_ERR;
    }
    sen0628_unpack(data, SEN0628_ZONES_8X8, mm);
    return I2C_BUS_OK;
}
