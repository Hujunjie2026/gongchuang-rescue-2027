/** @file dts_task.h
 * @brief 三路 DTS6012M 独立采集、只读台架查询。接线见 Docs/hardware/pinmap.md §2。
 */
#ifndef DTS_TASK_H
#define DTS_TASK_H

#include <stdint.h>
#include "cli.h"

/** @brief 调度前创建一个静态采集任务；仅 app_start 调用一次，不能在中断调用。 */
void dts_task_start(void);

/** @brief 原子读取右、左、后三路距离到 mm[3]，失效为 UINT16_MAX；返回采样快照读取时间 ms。仅任务调用。 */
uint32_t dts_snapshot_mm(uint16_t mm[3]);

/** @brief 打印三个方向的最近距离、读数年龄及累计错误，不访问器件。
 * @param argc 固定 1（无参数）。
 * @param argv 仅含命令名。
 * @return CLI_OK；仅 CLI 任务调用，不可在中断或并发调用。
 */
cli_result_t dts_cmd(int argc, char *argv[]);

#endif
