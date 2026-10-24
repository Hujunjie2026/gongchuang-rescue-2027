/**
 * @file cli_task.h
 * @brief 命令行任务：上电打印启动信息并自动自检一次，之后从 USART1 读命令并执行。
 *
 * 命令表与行为要求见 Code/Firmware/README.md §8（help、ver、uptime、selftest、led <0|1> <on|off>）。
 * 数据流：bsp/uart_rx（字节）→ protocol/line_asm（行）→ protocol/cli（命令）→ 本文件的处理函数。
 */
#ifndef CLI_TASK_H
#define CLI_TASK_H

/**
 * @brief 命令行任务入口（osThreadNew 的函数）。
 * @param argument 未使用
 *
 * 永不返回。所有打印都经 log_printf()，任务栈要能容纳它的格式化缓冲区（见 app.c 中的栈大小）。
 */
void cli_task(void *argument);

#endif /* CLI_TASK_H */
