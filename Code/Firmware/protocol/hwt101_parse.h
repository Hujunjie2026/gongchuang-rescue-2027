/**
 * @file hwt101_parse.h
 * @brief HWT101（WitMotion 单轴航向陀螺）串口数据流解析（纯逻辑）：找帧头、校验和、取角速度和航向角。模块前缀 hwt101_。
 *
 * 依据（本地资料文件夹是空的，用官方 SDK 源码作为一手资料）：
 *   WitMotion 官方 WitStandardProtocol_JY901（GitHub，commit e8f4e3af）Arduino/Arduino_sdk/wit_c_sdk.c
 *   WitSerialDataIn()：每帧 11 字节 = 0x55 | 类型 | 4 个 int16 小端 | 校验和（前 10 字节累加的低 8 位）；
 *   帧头不是 0x55 或校验和不对就丢掉 1 个字节重新找。REG.h：类型 0x52 = 角速度（GX GY GZ + 第 4 字），
 *   0x53 = 角度（Roll Pitch Yaw + 版本号）。例程 wit_c_sdk_normal.ino：角速度 = 原始值 / 32768 × 2000 °/s，
 *   角度 = 原始值 / 32768 × 180°。社区驱动 xhfb/hwt101（hwt101_uart.py）与此一致。
 *   HWT101 是单轴（Z）陀螺，只用 0x52 的 GZ 和 0x53 的 Yaw；其余字段照样解出，**实物输出哪些帧待接线后核实**（T5）。
 * 不依赖 HAL，电脑端有测试（tests/test_hwt101_parse.c）。
 */
#ifndef HWT101_PARSE_H
#define HWT101_PARSE_H

#include <stddef.h>
#include <stdint.h>

#define HWT101_HEAD 0x55u       /**< 帧头 */
#define HWT101_FRAME_LEN 11u    /**< 帧长 */
#define HWT101_TYPE_GYRO 0x52u  /**< 角速度帧 */
#define HWT101_TYPE_ANGLE 0x53u /**< 角度帧 */

/** 一帧的内容 */
typedef struct
{
    uint8_t type;   /**< 帧类型 0x50–0x5F */
    int16_t d[4];   /**< 4 个原始值（含义按类型：0x52 = GX GY GZ 第 4 字；0x53 = Roll Pitch Yaw 版本号） */
} hwt101_frame_t;

/** 解析统计（上电以来累计） */
typedef struct
{
    uint32_t frames;    /**< 校验通过的帧 */
    uint32_t bad_sum;   /**< 帧头对、校验和不对（丢 1 字节重找） */
    uint32_t skipped;   /**< 找帧头时丢掉的字节（含校验失败丢的） */
} hwt101_stats_t;

/** 解析器状态 */
typedef struct
{
    uint8_t buf[HWT101_FRAME_LEN]; /**< 正在拼的一帧 */
    uint8_t n;                     /**< 已收字节数 */
    hwt101_stats_t stats;          /**< 统计 */
} hwt101_parser_t;

/** 收到一帧好帧时的回调 */
typedef void (*hwt101_frame_cb_t)(const hwt101_frame_t *f, void *ctx);

/**
 * @brief 清零解析器。
 * @param p 解析器
 */
void hwt101_init(hwt101_parser_t *p);

/**
 * @brief 喂一段字节（任意切分，帧可以跨两次调用）。
 * @param p   解析器
 * @param buf 字节
 * @param n   个数
 * @param cb  每个好帧调用一次，可以为 NULL（只统计）
 * @param ctx 原样传给回调
 *
 * 校验失败时只丢 1 个字节再找（与官方 SDK 一致），数据里偶然出现的 0x55 不会让后面的好帧丢失。
 * 纯计算；同一个解析器只能在一个任务里用。
 */
void hwt101_feed(hwt101_parser_t *p, const uint8_t *buf, size_t n, hwt101_frame_cb_t cb, void *ctx);

/**
 * @brief 角速度原始值 → mdps（0.001 °/s，四舍五入）。
 * @param raw 原始值
 * @return raw × 2000000 / 32768，范围 ±2000000
 */
int32_t hwt101_gyro_mdps(int16_t raw);

/**
 * @brief 角度原始值 → 0.01°（四舍五入）。
 * @param raw 原始值
 * @return raw × 18000 / 32768，范围 −18000..17999（即 −180°..+179.99°）
 */
int32_t hwt101_angle_cdeg(int16_t raw);

#endif /* HWT101_PARSE_H */
