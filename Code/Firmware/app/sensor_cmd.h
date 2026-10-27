/**
 * @file sensor_cmd.h
 * @brief 命令行 `imu`、`tof`：传感器状态、最新数据、噪声统计（T13 供电对比用）。模块前缀 sensor_cmd_。
 *
 * 数据来自 app/sensors.h 的两个任务；命令本身不碰总线。比赛模式下只放行不带参数的形式（只读）。
 */
#ifndef SENSOR_CMD_H
#define SENSOR_CMD_H

#include "cli.h"

/** imu / tof 参数个数上限（不含命令名）：tof probe <n> <period_ms> 是 3 个 */
#define SENSOR_CMD_MAX_ARGS 3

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
 * probe <n> <period_ms>：暂停 tof 任务，自己按 period_ms（0..1000）间隔发 n 次（1..2000）ALLData，
 * 打印应答延迟分布、失败数、内容变化的帧数（≈ 传感器真实帧率）和无效点比例（4000 或 0 mm，见 T13-C），然后恢复任务。
 */
cli_result_t sensor_cmd_tof(int argc, char *argv[]);

/**
 * @brief `hwt [detect | read <ms> | rate200 | cal start|stop | zero | loopback]` 的处理函数（cli_handler_t）。
 * @param argc 1..3
 * @param argv 子命令
 * @return CLI_OK；参数错误或操作失败返回 CLI_ERR_HANDLER
 *
 * HWT101 还没到货，除 loopback 外**全部待实测**（T5）。USART3 由本命令独占使用（`uart loop 3` 也用它，不要同时用）。
 *   hwt                解析统计
 *   hwt detect         依次试 115200 / 9600，报告识别到的波特率
 *   hwt read <ms>      收 ms 毫秒（1..10000），打印帧数、帧率、最新校准后角速度和航向角
 *   hwt rate200        设 200 Hz 输出（9600 时先改 115200）并保存
 *   hwt cal start|stop 手动零偏采集开始 / 结束（车必须静止）
 *   hwt zero           航向角清零并保存
 *   hwt loopback       PD8↔PD9 短接时的串口环回自检（115200、9600 各 6 帧）
 * 只能在命令行任务里调用。
 */
cli_result_t sensor_cmd_hwt(int argc, char *argv[]);

#endif /* SENSOR_CMD_H */
