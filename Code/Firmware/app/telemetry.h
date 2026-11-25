/**
 * @file telemetry.h
 * @brief GT-24 主动遥测与调试预置路线启停，消息和周期见 Docs/protocols/nrf-link.md。
 * 开发与比赛共用启停白名单，遥测按预算发送。
 *
 * 链路打开时本任务一直持有射频所有权（nrf24_acquire）。命令行的 nrf 实验命令要先 telemetry_enable(false)
 * （`nrf off`），任务释放所有权之后它们才拿得到射频。
 * 进入比赛模式时 safety 任务会重新打开链路；比赛模式下关闭请求被忽略。
 */
#ifndef TELEMETRY_H
#define TELEMETRY_H

#include <stdbool.h>
#include <stdint.h>

#include "maix_link.h"

/** 遥测周期（ms）：用户要求 20 Hz（system-design.md §10 范围 20–50 Hz） */
#define TELEMETRY_PERIOD_MS 50u
/** nRF 频道：76 = 2.476 GHz（RPD 扫描最干净，T7） */
#define TELEMETRY_CHANNEL 76u
/** GT-24 芯片功率档 1 = −12 dBm（+ PA 约 +8 dBm，T7） */
#define TELEMETRY_PA_LEVEL 1u
/** 车端自动重发次数默认值（参数 0x0004 的默认值，E 项实测选取，T7-D） */
#define TELEMETRY_DEFAULT_RETRIES 15u

/** 吞吐量测试（telemetry_request_burst）的最长时间，ms */
#define TELEMETRY_BURST_MS_MAX 10000u

/** 链路统计快照（telemetry_get_stats 返回） */
typedef struct
{
    bool enabled;           /**< 链路开着（nrf on/off） */
    bool radio_ok;          /**< 最近一次射频配置成功 */
    maix_rx_stats_t frame;  /**< 帧层：好帧、CRC 错、按 seq 丢帧、丢弃字节 */
    uint32_t rx_pkts;       /**< 收到的无线包 */
    uint32_t rx_bad_pkt;    /**< 长度字节非法的无线包 */
    uint32_t rx_denied;     /**< 比赛模式下被丢弃的消息 */
    uint32_t rx_bad_len;    /**< 长度不符的消息 */
    uint32_t rx_cmd;        /**< 收到的合法启停请求（含重传） */
    uint32_t cmd_exec;      /**< 路线任务成功受理的请求计数，不含缓存回执 */
    uint8_t retries;        /**< 当前车端自动重发次数（ARC，0..15） */
    uint32_t tx_frames;     /**< 成功发出的帧（收到 ACK） */
    uint32_t tx_fail;       /**< 发送失败（重发用完或超时） */
    uint32_t burst_sent;    /**< 最近一次吞吐量测试发出的帧（含失败） */
    uint32_t burst_ok;      /**< 其中收到 ACK 的帧 */
    uint32_t burst_ms;      /**< 实际用时（ms） */
} telemetry_stats_t;

/**
 * @brief 创建 telemetry 任务。
 *
 * 在 app_start() 里、osKernelStart() 之前调用一次，且在 spi1_init()、battery_init() 之后。
 * 创建失败（堆不够）进入 Error_Handler()。任务等上电自检做完再配置射频（自检要看复位值）。
 */
void telemetry_start(void);

/**
 * @brief 打开或关闭链路（关闭后任务释放射频，供 nrf 实验命令使用）。
 * @param on true 打开
 * @return 已按请求切换返回 true；比赛模式下请求关闭，或等了 500 ms 任务仍没释放射频，返回 false
 *
 * 关闭时等任务确认释放射频所有权再返回。可在任意任务里调用，不能在中断里调用。
 */
bool telemetry_enable(bool on);

/**
 * @brief 链路是否打开。
 * @return 打开返回 true
 */
bool telemetry_is_enabled(void);

/**
 * @brief 请求一次吞吐量测试：连续发 TEST_BURST 帧 ms 毫秒（仅调试模式）。
 * @param ms 时长 1..TELEMETRY_BURST_MS_MAX
 * @return 已受理返回 true；链路关着、比赛模式或参数非法返回 false
 *
 * 只置请求，由任务执行；结果在统计的 burst_* 字段（执行期间不发遥测）。可在任意任务里调用。
 */
bool telemetry_request_burst(uint32_t ms);

/**
 * @brief 取统计快照。
 * @param out 输出
 *
 * 在锁内整体拷贝，字段之间一致。可在任意任务里调用，不能在中断里调用。
 */
void telemetry_get_stats(telemetry_stats_t *out);

/**
 * @brief 清零统计。
 *
 * 可在任意任务里调用。
 */
void telemetry_reset_stats(void);

#endif /* TELEMETRY_H */
