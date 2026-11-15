/**
 * @file hwt101.h
 * @brief HWT101 航向陀螺的串口驱动：波特率识别、读帧、写配置（输出速率、波特率、手动零偏、航向清零）。模块前缀 hwt101_。
 *
 * T5 真件在 115200 baud、RRATE=0x0B 下实收每类约 250 Hz；不能将寄存器档名称当作实测帧率。
 * 依据：维特官方《HWT101 协议》（语雀 wumwnr/ltst03/seuiba）、《HWT101 产品规格书》（语雀 wumwnr/docs/sgc4nf）；
 * 协议细节与组帧在 protocol/hwt101_parse.h（纯逻辑，有电脑端测试）。
 * 接线：USART3，PD8 = TX → HWT101 RX，PD9 = RX ← HWT101 TX（pinmap.md §2，PD8/PD9 是 5 V 容忍脚）；供电 5 V（power.md）。
 *
 * 两处资料矛盾：规格书写默认 115200，寄存器表写 BAUD 默认 0x0002 = 9600。所以识别时两个波特率都试（先 115200）。
 * 写设置的流程（协议「写格式」注意事项）：解锁 FF AA 69 88 B5 → 等 200 ms → 写寄存器 → 等 → 保存 FF AA 00 00 00；
 * 改波特率要在解锁后 10 s 内保存。手动零偏（FF AA A6 01/04 00）和读数不需要解锁。
 *
 * 常驻采集是默认 USART3 读者；改波特率、写配置或台架环回须成对取得/归还独占权。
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

/** @brief 创建被动接收任务与 USART3 所有权锁；仅在 app_start 中、调度器启动前调用一次。 */
void hwt101_start(void);

/** @brief CLI 检测、配置或环回前独占 USART3；等待最多 30 ms，成功须调用 exclusive_end。不可用于中断。 */
bool hwt101_exclusive_begin(void);

/** @brief 只在无外部串口数据时开始台架自环，先被动监听至多 300 ms；成功后由 CLI 调用 exclusive_end。 */
bool hwt101_loopback_begin(void);

/** @brief CLI 独占期间丢弃残留字节并交还 USART3；只允许取得独占权的任务调用。 */
void hwt101_exclusive_end(void);

/**
 * @brief 非阻塞读取无线遥测快照。只在任务调用，不在中断调用；只读，从不改变配置。
 * @param sample_ms 较早一帧在主控上的接收时刻，毫秒，32 位回绕；以下输出均不可为 NULL。
 * @param yaw_cdeg 航向角，0.01 度，±18000。
 * @param wz_mdps 已校正 Z 角速度，0.001 度/秒，±2000000。
 * @return 两类帧均在 250 ms 内且采集未被独占时返回真，否则输出不变。
 */
bool hwt101_latest(uint32_t *sample_ms, int16_t *yaw_cdeg, int32_t *wz_mdps);

/**
 * @brief 波特率识别：依次用 115200、9600 收 HWT101_DETECT_MS，收到足够好帧就停在那个波特率。
 * @param baud 输出识别到的波特率；都不行时为 0
 * @return 识别成功返回 true（USART3 留在该波特率）；失败时 USART3 回到 115200
 *
 * 阻塞约 0.3–0.6 s。必须在 CLI 独占期间调用。
 */
bool hwt101_detect_baud(uint32_t *baud);

/**
 * @brief 从后台采集观察 timeout_ms 窗口内的好帧增量和最新值，不从 DMA 抢读。
 * @param timeout_ms 等数据的时间（ms）
 * @param gyro       输出最新角速度（可为 NULL）；没收到时不改
 * @param angle      输出最新航向角（可为 NULL）；没收到时不改
 * @param gyro_seen  必填；时间窗内是否收到角速度帧，不表示窗口结束时仍在线
 * @param angle_seen 必填；时间窗内是否收到航向帧，不表示窗口结束时仍在线
 * @return 期间收到的好帧数
 *
 * 只允许在普通任务中调用，不得持有独占权。
 */
uint32_t hwt101_poll(uint32_t timeout_ms, hwt101_gyro_t *gyro, hwt101_angle_t *angle,
                     bool *gyro_seen, bool *angle_seen);

/**
 * @brief 解析统计。@return 解析器统计（好帧、坏校验、丢弃字节）
 */
hwt101_stats_t hwt101_stats(void);

/**
 * @brief 旧命令 rate200 保存高速档 RRATE=0x0B（T5 真件实测约 250 Hz/类）。9600 下先改成 115200：
 *        250 × 2 帧 × 11 字节 = 5500 B/s，9600 bps 只有约 960 B/s。
 * @return 命令都发出返回 true（HWT101 不回应答，是否生效要再 detect 看帧率）
 *
 * 阻塞约 1.5 s。必须在 CLI 独占期间调用。
 */
bool hwt101_config_200hz(void);

/**
 * @brief 手动零偏采集：开始（车完全静止后发）/ 结束（电机转动前发）。不需要解锁和保存。
 * @param start true = 开始（FF AA A6 01 00），false = 结束（FF AA A6 04 00）
 * @return 命令发出返回 true
 *
 * 官方「AGV 机器人推荐使用流程」（版本号 1003X.1.8 起）。必须在 CLI 独占期间调用。
 */
bool hwt101_gyro_cal(bool start);

/**
 * @brief 航向角清零（解锁 → CALIYAW = 0 → 保存）。
 * @return 命令发出返回 true
 *
 * 阻塞约 0.8 s。必须在 CLI 独占期间调用。
 */
bool hwt101_zero_yaw(void);

/**
 * @brief 环回自检（PD8↔PD9 短接时）：在 115200 和 9600 下各发 3 个合成的 0x52 / 0x53 帧，看解析器能否原样收回。
 * @param ok_115200 输出 115200 下收回的好帧数
 * @param ok_9600   输出 9600 下收回的好帧数
 * @return 两个波特率都收回 6 帧返回 true；结束后回到 115200
 *
 * 用来验证 USART3 收发、改波特率和解析器。断开实物后，必须先通过 loopback_begin 的静默检查。
 */
bool hwt101_loopback_test(uint32_t *ok_115200, uint32_t *ok_9600);

#endif /* HWT101_H */
