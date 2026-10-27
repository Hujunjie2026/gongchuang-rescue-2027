/**
 * @file sys_cmd.h
 * @brief 命令行 `top`：各任务 CPU 占用、栈余量最小值、堆余量、复位原因（浸泡测试 T15 用）。模块前缀 sys_cmd_。
 *
 * CPU 占用来自 FreeRTOS 运行时间统计（FreeRTOSConfig.h USER CODE：计数源 TIM2 1 MHz）；
 * 栈余量是 uxTaskGetSystemState 的 usStackHighWaterMark（任务创建以来栈的最少剩余，单位字 → 打印成字节）。
 * 比赛模式下也放行不带参数的 `top`（只读）。
 */
#ifndef SYS_CMD_H
#define SYS_CMD_H

#include "cli.h"

/**
 * @brief `top [ms]` 的处理函数（cli_handler_t）。
 * @param argc 1 或 2
 * @param argv argv[1] = 统计窗口 ms（100..10000，默认 1000）
 * @return CLI_OK；参数错误返回 CLI_ERR_HANDLER
 *
 * 取两次任务快照、相隔 ms 毫秒，按运行时间之差算每个任务的 CPU 占用（0.1%），
 * 「空闲」任务之外的总和就是 CPU 负载（中断时间算在被打断的任务头上）。
 * 只能在命令行任务里调用；阻塞 ms 毫秒。
 */
cli_result_t sys_cmd_top(int argc, char *argv[]);

/** wdg 测试假任务的时限（ms）：打开后 0.5 s 停止喂狗，再过 1.02–2.82 s 复位 */
#define SYS_CMD_WDG_TEST_MS 500u

/**
 * @brief `wdg [test]` 的处理函数（cli_handler_t）。
 * @param argc 1 或 2
 * @param argv argv[1] = "test"
 * @return CLI_OK；参数错误返回 CLI_ERR_HANDLER
 *
 * 不带参数：各被监视任务距上次报到的毫秒数、本次复位原因、看门狗复位次数、上一轮卡死的任务。
 * test：打开永不报到的假任务，约 0.5 s 后停止喂狗，芯片在 1.02–2.82 s 内被 IWDG 复位
 * （复位后启动信息应显示 reset=iwdg、stalled=test）。比赛模式下被命令行白名单拒绝。
 */
cli_result_t sys_cmd_wdg(int argc, char *argv[]);

/**
 * @brief `param [set <id> <value> | save | load | defaults]` 的处理函数（cli_handler_t）。
 * @param argc 1..4
 * @param argv 子命令与参数；id 十进制或 0x 开头十六进制
 * @return CLI_OK；参数错误或保存失败返回 CLI_ERR_HANDLER
 *
 * 不带参数：列出全部参数（编号、名字、当前值、默认值、范围、可写）和 Flash 记录序号。
 * set：改内存值（立即生效）；save：写 Flash（阻塞 45–400 ms）；load：重新从 Flash 读；defaults：恢复默认（只改内存）。
 * 只能在命令行任务里调用。比赛模式下只放行不带参数的形式。
 */
cli_result_t sys_cmd_param(int argc, char *argv[]);

#endif /* SYS_CMD_H */
