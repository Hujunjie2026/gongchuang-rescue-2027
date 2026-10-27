/**
 * @file hwt101.h
 * @brief HWT101 航向陀螺的串口驱动：波特率识别、读帧、写配置（输出速率、波特率、手动零偏、航向清零）。模块前缀 hwt101_。
 *
 * **全部待实测**（HWT101 还没到货，T5）：本模块只按官方资料写好并用 PD8↔PD9 环回验证了串口收发和改波特率。
 * 依据：维特官方《HWT101 协议》（语雀 wumwnr/ltst03/seuiba）、《HWT101 产品规格书》（语雀 wumwnr/docs/sgc4nf）；
 * 协议细节与组帧在 protocol/hwt101_parse.h（纯逻辑，有电脑端测试）。
 * 接线：USART3，PD8 = TX → HWT101 RX，PD9 = RX ← HWT101 TX（pinmap.md §2，PD8/PD9 是 5 V 容忍脚）；供电 5 V（power.md）。
 *
 * 两处资料矛盾：规格书写默认 115200，寄存器表写 BAUD 默认 0x0002 = 9600。所以识别时两个波特率都试（先 115200）。
 * 写设置的流程（协议「写格式」注意事项）：解锁 FF AA 69 88 B5 → 等 200 ms → 写寄存器 → 等 → 保存 FF AA 00 00 00；
 * 改波特率要在解锁后 10 s 内保存。手动零偏（FF AA A6 01/04 00）和读数不需要解锁。
 *
 * USART3 平时也被台架命令 `uart loop 3` 用；同一时间只能有一方使用（都在命令行任务里，天然不会同时）。
 */
#ifndef HWT101_H
#define HWT101_H

#include <stdbool.h>
#include <stdint.h>

#include "hwt101_parse.h"

/** 识别波特率时每个候选值收数据的时间（ms）：默认 10 Hz × 2 种帧，300 ms 内应收到约 6 帧 */
#define HWT101_DETECT_MS 300u
/** 识别成功需要的好帧数 */
#define HWT101_DETECT_MIN_FRAMES 2u

/**
 * @brief 打开 USART3 接收（第一次调用时），清零解析器。
 * @return 成功返回 true
 *
 * 只能在任务里调用。
 */
bool hwt101_open(void);

/**
 * @brief 波特率识别：依次用 115200、9600 收 HWT101_DETECT_MS，收到足够好帧就停在那个波特率。
 * @param baud 输出识别到的波特率；都不行时为 0
 * @return 识别成功返回 true（USART3 留在该波特率）；失败时 USART3 回到 115200
 *
 * 阻塞约 0.3–0.6 s。只能在任务里调用。待实测。
 */
bool hwt101_detect_baud(uint32_t *baud);

/**
 * @brief 把收到的字节喂给解析器，等最多 timeout_ms，取出期间最新的角速度和航向角。
 * @param timeout_ms 等数据的时间（ms）
 * @param gyro       输出最新角速度（可为 NULL）；没收到时不改
 * @param angle      输出最新航向角（可为 NULL）；没收到时不改
 * @return 期间收到的好帧数
 *
 * 只能在任务里调用（USART3 的唯一读者）。
 */
uint32_t hwt101_poll(uint32_t timeout_ms, hwt101_gyro_t *gyro, hwt101_angle_t *angle);

/**
 * @brief 解析统计。@return 解析器统计（好帧、坏校验、丢弃字节）
 */
hwt101_stats_t hwt101_stats(void);

/**
 * @brief 设成 200 Hz 输出并保存（RRATE = 0x0B）。当前若是 9600，先改成 115200（9600 带不动 200 Hz：
 *        200 × 2 帧 × 11 字节 = 4400 B/s，9600 bps 只有约 960 B/s）。
 * @return 命令都发出返回 true（HWT101 不回应答，是否生效要再 detect 看帧率）
 *
 * 阻塞约 1.5 s。只能在任务里调用。待实测。
 */
bool hwt101_config_200hz(void);

/**
 * @brief 手动零偏采集：开始（车完全静止后发）/ 结束（电机转动前发）。不需要解锁和保存。
 * @param start true = 开始（FF AA A6 01 00），false = 结束（FF AA A6 04 00）
 * @return 命令发出返回 true
 *
 * 官方「AGV 机器人推荐使用流程」（版本号 1003X.1.8 起）。只能在任务里调用。待实测。
 */
bool hwt101_gyro_cal(bool start);

/**
 * @brief 航向角清零（解锁 → CALIYAW = 0 → 保存）。
 * @return 命令发出返回 true
 *
 * 阻塞约 0.8 s。只能在任务里调用。待实测。
 */
bool hwt101_zero_yaw(void);

/**
 * @brief 环回自检（PD8↔PD9 短接时）：在 115200 和 9600 下各发 3 个合成的 0x52 / 0x53 帧，看解析器能否原样收回。
 * @param ok_115200 输出 115200 下收回的好帧数
 * @param ok_9600   输出 9600 下收回的好帧数
 * @return 两个波特率都收回 6 帧返回 true；结束后回到 115200
 *
 * 用来在 HWT101 到货前验证 USART3 收发、改波特率和解析器。只能在任务里调用。
 */
bool hwt101_loopback_test(uint32_t *ok_115200, uint32_t *ok_9600);

#endif /* HWT101_H */
