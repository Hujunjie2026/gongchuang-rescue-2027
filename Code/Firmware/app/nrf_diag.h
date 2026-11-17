/**
 * @file nrf_diag.h
 * @brief 调试遥测租约与快照；协议字段和档位见 Docs/protocols/nrf-link.md。
 *
 * 只由 telemetry 任务调用。一次最多准备一包，不操作射频，不消耗控制任务的传感器/编码器增量。
 */
#ifndef NRF_DIAG_H
#define NRF_DIAG_H

#include "nrf_msg.h"

/** @brief 停止诊断并丢弃正在分片的帧；仅 telemetry 任务可调，常数时间。 */
void nrf_diag_reset(void);

/**
 * @brief 配置或续租（有效期 3000 ms）；仅 telemetry 任务可调。
 * @param mask 位 0..3 对应 IMU/点阵/双编码器/健康，0 用于停止。
 * @param profile 0=停，1/2/3=低/中/高档，4=单张点阵（mask 必须为 2）。
 * @param now_ms 当前系统节拍，单位 ms，允许 32 位回绕。
 * @return 调试模式且参数有效时返回 true；非法组合不会覆盖有效订阅。
 */
bool nrf_diag_configure(uint8_t mask, uint8_t profile, uint32_t now_ms);

/** @brief 检查并清理超时或比赛模式下的订阅。
 * @param now_ms 当前系统节拍，ms。@return 此刻订阅有效；仅 telemetry 任务可调。
 */
bool nrf_diag_active(uint32_t now_ms);

/** @brief 按本档预算选取一个新样本或同一冻结点阵的一行。
 * @param now_ms 当前系统节拍，ms。@param out 返回一条消息；无包时不得使用。
 * @return 有数据可发时 true；仅在已收完上行、应答及基本状态优先处理后从 telemetry 任务调用。
 */
bool nrf_diag_next(uint32_t now_ms, nrf_msg_t *out);

/** @brief 比赛锁定时自动发送同帧点阵与双编码器，不接受 PC 配置，也不继承调试租约。
 * @param now_ms 当前系统节拍，单位 ms，允许回绕。
 * @param out 成功时的一条下行消息；无数据时不得使用。
 * @return 有包可发时 true；仅 telemetry 任务在基本状态和应答之后调用。
 */
bool nrf_match_next(uint32_t now_ms, nrf_msg_t *out);

#endif /* NRF_DIAG_H */
