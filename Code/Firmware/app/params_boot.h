/** @file params_boot.h
 * @brief 上电自检前的内部恢复入口；交互命令只用 params.h 的比赛锁接口。
 */
#ifndef PARAMS_BOOT_H
#define PARAMS_BOOT_H
#include <stdbool.h>

/** @brief 由启动任务在调度器启动后调用一次，恢复持久参数，即使 KEY0 已先启动。
 * @return 成功应用合法记录返回 true；没有记录或本次上电已尝试过则返回 false。
 * 只供上电初始化，不在中断调用，也不注册为命令。
 */
bool params_boot_load_once(void);

#endif
