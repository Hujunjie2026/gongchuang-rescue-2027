/**
 * @file nrf_diag.h
 * @brief 固定预算遥测与只读快照；协议字段和档位见 Docs/protocols/nrf-link.md。
 *
 * 只由 telemetry 任务调用。一次最多准备一包，不操作射频，不消耗控制任务的传感器/编码器增量。
 */
#ifndef NRF_DIAG_H
#define NRF_DIAG_H

#include "nrf_msg.h"

/** @brief 停止诊断并丢弃正在分片的帧；仅 telemetry 任务可调，常数时间。 */
void nrf_diag_reset(void);

/** @brief 按固定预算选取一个新样本或同一冻结点阵的一行。
 * @param now_ms 当前系统节拍，ms。@param out 返回一条消息；无包时不得使用。
 * @return 有数据可发时 true；仅在已收完上行、应答及基本状态优先处理后从 telemetry 任务调用。
 */
bool nrf_diag_next(uint32_t now_ms, nrf_msg_t *out);

#endif /* NRF_DIAG_H */
