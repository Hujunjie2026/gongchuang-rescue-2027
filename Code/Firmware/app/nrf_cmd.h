/**
 * @file nrf_cmd.h
 * @brief 命令行 `nrf`：nRF 链路统计与台架实验（射频配置、信道扫描、收包、发包、寄存器读写）。模块前缀 nrf_cmd_。
 *
 * 实验子命令用来实测 PC 端收发器的空中参数（Docs/protocols/nrf-link.md §2、Docs/tests/measurement-guide.md T7）。
 * 它们直接操作射频，链路（telemetry 任务）开着时会被拒绝，先 `nrf off`。比赛模式下只放行不带参数的 `nrf`。
 */
#ifndef NRF_CMD_H
#define NRF_CMD_H

#include "cli.h"

/** 命令表里 nrf 的参数个数上限（不含命令名）：nrf cfg <ch> <rate> <crc> <flags> <plen> <addr> 是 7 个 */
#define NRF_CMD_MAX_ARGS 7

/**
 * @brief `nrf ...` 的处理函数（cli_handler_t）。
 * @param argc 参数个数（含命令名），1..NRF_CMD_MAX_ARGS + 1
 * @param argv argv[0] = "nrf"，argv[1] 是子命令
 * @return CLI_OK；参数错误或操作失败返回 CLI_ERR_HANDLER（已打印原因）
 *
 * 子命令（输出都是一行行 key=value，Code/Tools/nrf_probe.py 按名字解析）：
 *   nrf                                   链路与驱动统计
 *   nrf on | off                          打开 / 关闭链路（telemetry 任务释放射频，实验命令要先 off）
 *   nrf reset                             清零链路统计
 *   nrf burst <ms>                        吞吐量测试：telemetry 任务连续发满长帧 ms 毫秒（1..10000）
 *   nrf arc <0..15>                       改车端自动重发次数（= param set 4 <n>，只改内存；永久保存用 param save）
 *   nrf cfg <ch> <rate> <crc> <flags> <plen> <addr>
 *        ch 0..125；rate 250k|1m|2m；crc 1|2；flags 由 a（自动应答）d（动态包长）组成，都不要写 -；
 *        plen 静态包长 1..32；addr 10 位十六进制，按寄存器写入顺序（第一个字节先传，最低字节）
 *   nrf scan <sweeps>                     RPD 信道扫描 0..125，每个信道采 sweeps 次（1..500），只收不发
 *   nrf listen <ms>                       按当前配置收包 ms 毫秒（1..60000），每包打印一行
 *   nrf send <hex>                        按当前配置发一包
 *   nrf reg <addr> [hex]                  读（5 字节）或写一个寄存器，addr 两位十六进制
 * 只能在命令行任务里调用；scan / listen 会阻塞到结束。
 */
cli_result_t nrf_cmd(int argc, char *argv[]);

#endif /* NRF_CMD_H */
