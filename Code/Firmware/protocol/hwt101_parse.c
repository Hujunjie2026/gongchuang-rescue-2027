/**
 * @file hwt101_parse.c
 * @brief HWT101 串口数据流解析的实现，接口说明与依据见 hwt101_parse.h。
 */
#include "hwt101_parse.h"

#include <string.h>

/** 16 位有符号满量程（2^15） */
#define HWT101_HALF_SCALE 32768

void hwt101_init(hwt101_parser_t *p)
{
    memset(p, 0, sizeof *p);
}

/**
 * @brief 前 10 字节累加和的低 8 位（官方 SDK __CaliSum）。
 * @param b 一帧
 * @return 校验和
 */
static uint8_t frame_sum(const uint8_t *b)
{
    uint8_t s = 0;
    for (unsigned i = 0; i < HWT101_FRAME_LEN - 1u; i++)
    {
        s = (uint8_t)(s + b[i]);
    }
    return s;
}

/**
 * @brief 丢掉缓冲区第 1 个字节，其余前移（重新找帧头）。
 * @param p 解析器
 */
static void drop_one(hwt101_parser_t *p)
{
    p->n--;
    memmove(p->buf, &p->buf[1], p->n);
    p->stats.skipped++;
}

void hwt101_feed(hwt101_parser_t *p, const uint8_t *buf, size_t n, hwt101_frame_cb_t cb, void *ctx)
{
    for (size_t i = 0; i < n; i++)
    {
        p->buf[p->n++] = buf[i];
        // 循环处理：丢字节后缓冲区里剩下的可能又凑成一帧（或又需要再丢）
        for (;;)
        {
            // 第 1 字节必须是帧头
            if (p->n > 0u && p->buf[0] != HWT101_HEAD)
            {
                drop_one(p);
                continue;
            }
            if (p->n < HWT101_FRAME_LEN)
            {
                break;
            }
            // 凑满 11 字节：校验和不对只丢 1 字节重找（数据里的 0x55 可能是假帧头）
            if (frame_sum(p->buf) != p->buf[HWT101_FRAME_LEN - 1u])
            {
                p->stats.bad_sum++;
                drop_one(p);
                continue;
            }
            // 好帧：4 个 int16 小端（官方 SDK：usData[k] = buf[2k+3] << 8 | buf[2k+2]）
            hwt101_frame_t f;
            f.type = p->buf[1];
            for (int k = 0; k < 4; k++)
            {
                f.d[k] = (int16_t)(uint16_t)(p->buf[2 + 2 * k] | ((uint16_t)p->buf[3 + 2 * k] << 8));
            }
            p->stats.frames++;
            p->n = 0;
            if (cb != NULL)
            {
                cb(&f, ctx);
            }
            break;
        }
    }
}

bool hwt101_decode_gyro(const hwt101_frame_t *f, hwt101_gyro_t *out)
{
    if (f->type != HWT101_TYPE_GYRO)
    {
        return false;
    }
    // DATA2 = 原始 Z 角速度，DATA3 = 校准后 Z 角速度（官方协议「角速度输出」表）
    out->raw_wz = f->d[1];
    out->wz = f->d[2];
    return true;
}

bool hwt101_decode_angle(const hwt101_frame_t *f, hwt101_angle_t *out)
{
    if (f->type != HWT101_TYPE_ANGLE)
    {
        return false;
    }
    // DATA3 = 航向角，DATA4 = 版本号（官方协议「角度输出」表）
    out->yaw = f->d[2];
    out->version = (uint16_t)f->d[3];
    return true;
}

void hwt101_build_write(uint8_t reg, uint16_t val, uint8_t out[HWT101_CMD_LEN])
{
    // 写格式：FF AA | 寄存器 | 数据低 8 位 | 数据高 8 位（官方协议「写格式」）
    out[0] = 0xFFu;
    out[1] = 0xAAu;
    out[2] = reg;
    out[3] = (uint8_t)(val & 0xFFu);
    out[4] = (uint8_t)(val >> 8);
}

/**
 * @brief 有符号除法四舍五入（远离 0 取半）。
 * @param num 被除数
 * @param den 除数，> 0
 * @return round(num / den)
 */
static int32_t div_round(int64_t num, int64_t den)
{
    return (int32_t)(num >= 0 ? (num + den / 2) / den : (num - den / 2) / den);
}

int32_t hwt101_gyro_mdps(int16_t raw)
{
    // 原始值 / 32768 × 2000 °/s，再 × 1000 → mdps；乘积约 6.6e10，用 64 位
    return div_round((int64_t)raw * 2000000, HWT101_HALF_SCALE);
}

int32_t hwt101_angle_cdeg(int16_t raw)
{
    // 原始值 / 32768 × 180°，再 × 100 → 0.01°
    return div_round((int64_t)raw * 18000, HWT101_HALF_SCALE);
}
