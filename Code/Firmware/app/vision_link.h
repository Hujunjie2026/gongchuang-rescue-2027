/**
 * @file vision_link.h
 * @brief vision_link 任务：经 USART2 与 MaixCAM2 收发协议帧、做时间同步、统计链路质量。模块前缀 vision_link_。
 *
 * 依据：Docs/plan/system-design.md §10（vision_link：事件驱动，优先级「中」）；
 * Docs/protocols/maixcam-stm32.md v0.2（帧、消息、时间同步、200 ms 离线判定）。
 * 帧层、消息层、时间同步的纯逻辑分别在 protocol/maix_link、maix_msg、time_sync（电脑端有测试）。
 *
 * 发送：HEARTBEAT 10 Hz、TIME_SYNC_REQ 1 Hz、POSE 50 Hz。POSE 目前填 (0, 0, 0)：
 * HEARTBEAT 的 mode 跟随一键启动（safety_task.h）。
 * TODO(胡珺杰): est 任务（EKF）完成后改为发送真实位姿；side/start_zone 接入选边。
 * 接收：统计各类消息、未知 msg_id、长度不符；TIME_SYNC_RESP 交给时间同步估计器；
 * 超过 200 ms 没收到任何帧判定视觉离线（协议 §5）。各消息的业务处理（目标、对手、地标）等策略层实现后再接。
 *
 * 本任务是 USART2 流缓冲区的唯一读者（uart_rx 要求单读者）。台架上要用 `uart loop 2` 时，先 `vlink off`。
 */
#ifndef VISION_LINK_H
#define VISION_LINK_H

#include <stdbool.h>
#include <stdint.h>

#include "maix_link.h"
#include "maix_msg.h"

/** 视觉端发来的消息种类数：STATUS(0x81) 到 CLAW_CHECK(0x86) 连续编号，共 6 种 */
#define VISION_LINK_RX_TYPES (MAIX_MSG_CLAW_CHECK - MAIX_MSG_STATUS + 1)

/** 链路统计快照（vision_link_get_stats 返回） */
typedef struct
{
    bool enabled;                /**< 链路是否开启（vlink on/off） */
    bool online;                 /**< 最近 200 ms 内收到过帧 */
    uint32_t offline_events;     /**< 从在线变为离线的次数 */
    maix_rx_stats_t frame;       /**< 帧层统计：好帧、CRC 错、版本不符、按 seq 丢帧、丢弃字节 */
    uint32_t unknown_ids;        /**< 未知（或未实现）msg_id 的帧数 */
    uint32_t len_mismatch;       /**< payload 长度与消息定义不符的帧数 */
    /** 收到的帧数，下标 0..5 依次是 STATUS、TIME_SYNC_RESP、TARGETS、OPPONENT、LANDMARKS、CLAW_CHECK */
    uint32_t rx_by_type[VISION_LINK_RX_TYPES];
    uint32_t tx_frames;          /**< 发出的帧数 */
    uint32_t tx_fail;            /**< 发送失败的帧数 */
    uint32_t sync_accepted;      /**< 被接受的时间同步样本数 */
    uint32_t sync_rejected;      /**< 因 RTT 过大被丢弃的样本数 */
    uint32_t rtt_last_us;        /**< 最近一次往返时间，µs */
    uint32_t rtt_min_us;         /**< 被接受样本的最小往返时间，µs（还没有样本时为 0） */
    uint32_t rtt_max_us;         /**< 被接受样本的最大往返时间，µs */
    uint32_t rtt_avg_us;         /**< 被接受样本的平均往返时间，µs */
    bool offset_valid;           /**< 偏移估计是否有效 */
    int32_t offset_us;           /**< 「相机时钟 − STM32 时钟」，µs（滑动中位数） */
} vision_link_stats_t;

/**
 * @brief 创建 vision_link 任务（默认开启链路）。
 *
 * 在 osKernelInitialize() 之后、osKernelStart() 之前调用一次（app_start()），且在 uart_tx_init() 之后。
 * 创建失败（堆不够）时进入 Error_Handler()。不能在中断里调用。
 */
void vision_link_start(void);

/**
 * @brief 打开或关闭链路：关闭后任务不再收发 USART2（把串口让给 uart loop 2 等台架测试）。
 * @param on true 打开
 *
 * 打开时清空帧解析器的半帧残留。关闭时等任务确认停止读 USART2 再返回（最多约 50 ms），
 * 返回后调用方可以安全地读 USART2。比赛模式下关闭请求被忽略（链路保持打开）。
 * 可在任意任务里调用（关闭时会阻塞），不能在中断里调用。
 */
void vision_link_enable(bool on);

/**
 * @brief 链路是否开启。
 * @return 开启返回 true
 */
bool vision_link_is_enabled(void);

/**
 * @brief 取统计快照。
 * @param out 输出
 *
 * 在临界区里整体拷贝，字段之间一致。可在任意任务里调用，不能在中断里调用。
 */
void vision_link_get_stats(vision_link_stats_t *out);

/**
 * @brief 清零统计和时间同步估计（帧解析器重新开始数 seq）。
 *
 * 可在任意任务里调用，不能在中断里调用。
 */
void vision_link_reset_stats(void);

#endif /* VISION_LINK_H */
