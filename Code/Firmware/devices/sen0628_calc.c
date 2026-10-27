/**
 * @file sen0628_calc.c
 * @brief SEN0628 包协议纯逻辑的实现，接口说明见 sen0628_calc.h。
 */
#include "sen0628_calc.h"

/** 命令包固定头长：包头、参数个数高、低、命令码 */
#define SEN0628_CMD_HDR 4u
/** 设置模式的参数个数（库 setRangingMode：length = 4） */
#define SEN0628_SETMODE_NARGS 4u

size_t sen0628_build_cmd(uint8_t cmd, const uint8_t *args, size_t nargs, uint8_t *out)
{
    if (nargs > SEN0628_CMD_MAX - SEN0628_CMD_HDR || (nargs > 0u && args == NULL))
    {
        return 0;
    }
    // 「参数个数」字段 = 参数字节数 + 1（命令码本身也算一个，库：argsNumL = (length + 1) & 0xFF）
    size_t num = nargs + 1u;
    out[0] = SEN0628_HEAD;
    out[1] = (uint8_t)(num >> 8);
    out[2] = (uint8_t)(num & 0xFFu);
    out[3] = cmd;
    for (size_t i = 0; i < nargs; i++)
    {
        out[SEN0628_CMD_HDR + i] = args[i];
    }
    return SEN0628_CMD_HDR + nargs;
}

size_t sen0628_build_set_mode(uint8_t side, uint8_t *out)
{
    if (side != 4u && side != 8u)
    {
        return 0;
    }
    // 参数 {0, 0, 0, N}：库把 eMatrix_t 放在 args[3]，前 3 字节填 0
    const uint8_t args[SEN0628_SETMODE_NARGS] = {0, 0, 0, side};
    return sen0628_build_cmd(SEN0628_CMD_SETMODE, args, SEN0628_SETMODE_NARGS, out);
}

sen0628_resp_t sen0628_parse_head(uint8_t status, const uint8_t tail[3], uint8_t expect,
                                  uint16_t *len)
{
    // 状态只能是成功或失败（0xFF 由调用方先处理）
    if (status != SEN0628_STATUS_OK && status != SEN0628_STATUS_FAIL)
    {
        return SEN0628_RESP_BAD;
    }
    // 命令码要和刚发的命令一致，否则是上一条命令残留的应答
    if (tail[0] != expect)
    {
        return SEN0628_RESP_BAD;
    }
    // 长度小端；超过 8×8 帧的大小说明读错位了
    uint16_t n = (uint16_t)(tail[1] | ((uint16_t)tail[2] << 8));
    if (n > SEN0628_DATA_MAX)
    {
        return SEN0628_RESP_BAD;
    }
    *len = n;
    return status == SEN0628_STATUS_OK ? SEN0628_RESP_OK : SEN0628_RESP_FAIL;
}

void sen0628_unpack(const uint8_t *data, size_t n, uint16_t *mm)
{
    // 每个测点 uint16 小端（库 getFixedPointData：buf[1] << 8 | buf[0]）
    for (size_t i = 0; i < n; i++)
    {
        mm[i] = (uint16_t)(data[2u * i] | ((uint16_t)data[2u * i + 1u] << 8));
    }
}
