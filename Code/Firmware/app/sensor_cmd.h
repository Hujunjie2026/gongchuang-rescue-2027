/**
 * @file sensor_cmd.h
 * @brief 命令行 `imu`、`tof`：传感器状态、最新数据、噪声统计（T13 供电对比用）。模块前缀 sensor_cmd_。
 *
 * 数据来自 app/sensors.h 的两个任务；命令本身不碰总线。比赛模式下只放行不带参数的形式（只读）。
 */
#ifndef SENSOR_CMD_H
#define SENSOR_CMD_H

#include "cli.h"

/** imu / tof 参数个数上限（不含命令名）：noise <n> 是 2 个 */
#define SENSOR_CMD_MAX_ARGS 2

/**
 * @brief `imu [noise <n>]` 的处理函数（cli_handler_t）。
 * @param argc 1 或 3
 * @param argv argv[1] = "noise"，argv[2] = 样本数 10..10000
 * @return CLI_OK；参数错误、传感器离线或等不到样本返回 CLI_ERR_HANDLER
 *
 * 不带参数：状态、统计、最新一帧（mg、mdps）。
 * noise：连续取 n 个新样本，打印每个轴的均值、标准差、最小、最大（静止放置时标准差就是噪声）。
 * 只能在命令行任务里调用；noise 阻塞约 n × 10 ms。
 */
cli_result_t sensor_cmd_imu(int argc, char *argv[]);

/**
 * @brief `tof [noise <n>]` 的处理函数（cli_handler_t）。
 * @param argc 1 或 3
 * @param argv argv[1] = "noise"，argv[2] = 帧数 5..1000
 * @return 同 sensor_cmd_imu
 *
 * 不带参数：状态、统计、最新一帧 8×8（mm）。
 * noise：连续取 n 个新帧，打印每个测点的标准差（0.1 mm）8×8 表、均值 8×8 表，
 * 以及 64 个测点标准差的中位数和最大值。只能在命令行任务里调用；阻塞约 n × 66 ms。
 */
cli_result_t sensor_cmd_tof(int argc, char *argv[]);

#endif /* SENSOR_CMD_H */
