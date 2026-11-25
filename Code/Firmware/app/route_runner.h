/** @file route_runner.h @brief T7 离线路线状态机；任务独占，时钟单位 ms，协议见 nrf-link.md §3.2。 */
#ifndef ROUTE_RUNNER_H
#define ROUTE_RUNNER_H
#include "route_feedback.h"

/** 路线所有者发布的事实；线路定义见 nrf-link.md §3。flags bit0 本轮曾成功施加输出，
 * bit1 待归档记录不完整。复位恢复时原运行阶段和详细原因未知。
 */
typedef struct {
    uint32_t sample_ms; /**< 路线任务实际发布时刻；无线重发快照不推进此时钟。 */
    uint32_t run_id, archive_id;
    uint8_t phase, reason, flags;
    uint8_t archive_flags; /**< 已封存记录的 RUN_END_* 原因位；运动结束原因独立报告。 */
} route_status_t;

/** @brief 仅路线任务调用，取当前轮次快照；无时钟、存储 I/O 或执行器操作。 */
route_status_t route_runner_status(void);

/** @brief 上电时恢复待取日志；从不恢复运动。任务调用一次。 */
void route_runner_init(void);
/** @brief 任务处理 22 字节请求并填写回复；generation 为入队时的停车序号，失效的 START 不得发车。 */
void route_runner_command(const uint8_t request[22], uint8_t reply[22], uint32_t generation);
/** @brief 单任务周期调用；now 为 32 位毫秒时基，debug 为实时比赛锁状态。 */
void route_runner_tick(uint32_t now, bool debug, const route_feedback_t *feedback);
/** @brief 本地运行或准备期间需要读取传感器，供任务决定是否取快照。 */
bool route_runner_active(void);
/** @brief 返回持有驱动的路线轮号。调用方须持任务临界区并已确认 motor_route_owned()；
 * 轮号在认领前分配，在释放前保持不变。无 I/O，供定向停车识别刚完成认领的实体启动。
 */
uint32_t route_runner_drive_id(void);
#endif
