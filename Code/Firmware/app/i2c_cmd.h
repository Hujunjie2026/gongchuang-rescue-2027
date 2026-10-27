/**
 * @file i2c_cmd.h
 * @brief 命令行 `i2c`：I²C 总线统计与台架实验（扫描地址、接线诊断、按时序写后读）。模块前缀 i2c_cmd_。
 *
 * 用来实测 SEN0628 / BMI323 板上中转 MCU 的应答时序（Docs/tests/measurement-guide.md T13），
 * 以及接线后确认传感器在线。比赛模式下只放行不带参数的 `i2c`（只读统计）。
 */
#ifndef I2C_CMD_H
#define I2C_CMD_H

#include "cli.h"

/** 命令表里 i2c 的参数个数上限（不含命令名）：i2c xfer <bus> <addr> <hex|-> <delay_ms> <rdlen> 是 6 个 */
#define I2C_CMD_MAX_ARGS 6

/**
 * @brief `i2c ...` 的处理函数（cli_handler_t）。
 * @param argc 参数个数（含命令名），1..I2C_CMD_MAX_ARGS + 1
 * @param argv argv[0] = "i2c"，argv[1] 是子命令
 * @return CLI_OK；参数错误返回 CLI_ERR_HANDLER（已打印原因）
 *
 * 子命令（输出是 key=value 行）：
 *   i2c                                         两条总线的累计统计
 *   i2c scan <1|2>                              扫描 0x08..0x77，打印有应答的地址
 *   i2c lines <1|2>                             接线诊断：逐根拉低 SCL / SDA，读回是否真的变低
 *   i2c xfer <1|2> <addr> <hex|-> <delay_ms> <rdlen>
 *        先写 hex（- 表示不写），等 delay_ms（0..1000），再读 rdlen 字节（0..64，0 表示不读）；
 *        addr 两位十六进制。打印每一步的结果和耗时（µs）。
 * 只能在命令行任务里调用；会和传感器任务抢同一条总线（总线锁保证不会交错），实验时数据可能被打乱。
 */
cli_result_t i2c_cmd(int argc, char *argv[]);

#endif /* I2C_CMD_H */
