/**
 * @file hwt101_parse.h
 * @brief HWT101（WitMotion 单轴航向陀螺）串口协议（纯逻辑）：数据帧解析、按字段解码、写寄存器命令组帧。模块前缀 hwt101_。
 *
 * 依据：维特官方《HWT101 协议》（语雀 wumwnr/ltst03/seuiba，2026-10-28 取全文；资料清单见本地
 * 元器件资料/HWT101Z轴传感器/HWT101产品资料.txt）：
 *   读格式：每帧 11 字节 = 0x55 | 类型 | DATA1..DATA4（各 int16 小端）| SUMCRC（前 10 字节累加的低 8 位）。
 *   HWT101 只输出两种帧（寄存器表里没有输出内容选择寄存器）：
 *     0x52 角速度：DATA1 = 0，DATA2 = 原始 Z 角速度 RWz，DATA3 = 校准后 Z 角速度 Wz，DATA4 = 0；
 *     0x53 角度：  DATA1 = DATA2 = 0，DATA3 = 航向角 Yaw，DATA4 = 版本号；
 *     角速度 = 原始值 / 32768 × 2000 °/s，角度 = 原始值 / 32768 × 180°。
 *     （按 0 起的字节序号：0x52 的第 4–5 字节是 RWz、第 6–7 字节是 Wz；0x53 的第 6–7 字节是 Yaw、第 8–9 字节是版本号。）
 *   写格式：FF AA | 寄存器 | 数据低 | 数据高；改设置前先解锁（KEY 0x69 写 0xB588），之后保存（SAVE 0x00 写 0）。
 *   帧头不对或校验和不对丢 1 字节重找，同官方 SDK（WitStandardProtocol_JY901 commit e8f4e3af，wit_c_sdk.c）。
 *   规格书写陀螺量程 ±400 °/s，协议的换算系数仍是 2000 °/s 满量程，按协议换算。
 * 不依赖 HAL，电脑端有测试（tests/test_hwt101_parse.c）。
 */
#ifndef HWT101_PARSE_H
#define HWT101_PARSE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define HWT101_HEAD 0x55u       /**< 帧头 */
#define HWT101_FRAME_LEN 11u    /**< 帧长 */
#define HWT101_TYPE_GYRO 0x52u  /**< 角速度帧 */
#define HWT101_TYPE_ANGLE 0x53u /**< 角度帧 */

/** 一帧的内容（未按类型解释） */
typedef struct
{
    uint8_t type;   /**< 帧类型（0x52 / 0x53；其他类型也照样交出，由调用方忽略） */
    int16_t d[4];   /**< DATA1..DATA4 原始值（含义见文件头） */
} hwt101_frame_t;

/** 0x52 角速度帧 */
typedef struct
{
    int16_t raw_wz; /**< 原始 Z 角速度（DATA2），× 2000 / 32768 °/s */
    int16_t wz;     /**< 校准后 Z 角速度（DATA3），× 2000 / 32768 °/s；定位用这个 */
} hwt101_gyro_t;

/** 0x53 角度帧 */
typedef struct
{
    int16_t yaw;      /**< 航向角（DATA3），× 180 / 32768 °；上电归零（规格书：断电不保存） */
    uint16_t version; /**< 固件版本号（DATA4） */
} hwt101_angle_t;

/* ---- 寄存器与命令（官方协议寄存器表） ---- */
#define HWT101_REG_SAVE 0x00u     /**< 保存 0x0000 / 重启 0x00FF / 恢复出厂 0x0001 */
#define HWT101_REG_RRATE 0x03u    /**< 0x06 默认 10 Hz；0x0B 标称 200 Hz，本车 T5 实测每类约 250 Hz */
#define HWT101_REG_BAUD 0x04u     /**< 波特率：0x02 = 9600（寄存器表默认），0x06 = 115200 */
#define HWT101_REG_KEY 0x69u      /**< 解锁：写 0xB588 */
#define HWT101_REG_CALIYAW 0x76u  /**< 写 0 = Z 轴角度归零 */
#define HWT101_REG_GYRO_CAL 0xA6u /**< 手动获取零偏：写 1 开始、写 4 结束（AGV 推荐流程，不需要解锁和保存） */
#define HWT101_KEY_UNLOCK 0xB588u
#define HWT101_RRATE_200HZ 0x0Bu
#define HWT101_BAUD_9600 0x02u
#define HWT101_BAUD_115200 0x06u
#define HWT101_GYRO_CAL_START 0x0001u
#define HWT101_GYRO_CAL_STOP 0x0004u
/** 写命令长度：FF AA 寄存器 低 高 */
#define HWT101_CMD_LEN 5u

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
 * @brief 把 0x52 帧解释成角速度。
 * @param f   帧
 * @param out 输出
 * @return 是 0x52 帧返回 true
 */
bool hwt101_decode_gyro(const hwt101_frame_t *f, hwt101_gyro_t *out);

/**
 * @brief 把 0x53 帧解释成航向角和版本号。
 * @param f   帧
 * @param out 输出
 * @return 是 0x53 帧返回 true
 */
bool hwt101_decode_angle(const hwt101_frame_t *f, hwt101_angle_t *out);

/**
 * @brief 组写寄存器命令 FF AA | reg | 值低 | 值高。
 * @param reg 寄存器地址
 * @param val 16 位值
 * @param out 输出 5 字节
 */
void hwt101_build_write(uint8_t reg, uint16_t val, uint8_t out[HWT101_CMD_LEN]);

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
