/**
 * @file safety_task.h
 * @brief safety 任务：目前负责一键启动（KEY0 轮询 + 比赛模式锁），并对外提供当前运行模式。模块前缀 safety_。
 *
 * 依据：Docs/plan/system-design.md §9（比赛模式忽略一切人工控制指令）、§10（safety 任务，优先级「高」）；
 * Docs/hardware/pinmap.md（一键启动 = KEY0 PB9，按下接 GND，GPIO 轮询 ≥ 1 kHz，软件消抖）。
 * 判定规则和命令把关的纯逻辑在 safety/match_lock.h（电脑端有测试）。
 *
 * 进入比赛模式时本任务做三件事（只做一次）：
 *   1. 记下启动时刻（比赛计时起点）；
 *   2. 两路电机滑行，并让电机驱动从此拒绝人工指令（motor_lock_manual）：调试模式下还在执行的
 *      motor 命令不能延续到比赛中；
 *   3. 把调试中可能被关掉的 MaixCAM2 链路和 nRF 链路重新打开（vlink off、nrf off 只用于台架）。
 *
 * 命令行把关（safety_cli_gate）是「先查模式、再执行」，查完到执行之间可能恰好切换到比赛模式。
 * 所以凡是会改变车辆行为的执行点自己再查一次：电机（motor_lock_manual）、关链路（vision_link_enable、
 * telemetry_enable）、
 * LED 手动控制（心跳任务在比赛模式下忽略手动状态）、uart loop（每包检查，比赛模式立即停止）。
 *
 * TODO(胡珺杰): 健壮性一项（看门狗改由本任务按各任务报到情况喂狗、运动状态判定、安全反射）在这里继续扩展。
 */
#ifndef SAFETY_TASK_H
#define SAFETY_TASK_H

#include <stdbool.h>
#include <stdint.h>

#include "match_lock.h"

#include "wdg_monitor.h"

/**
 * @brief 被监视的任务报到（喂狗规则见 safety/wdg_monitor.h）。
 * @param task 任务
 *
 * 在各任务主循环里、以及任何可能超过时限的阻塞等待里调用。任意任务可调，不能在中断里调用。
 */
void safety_wdg_checkin(wdg_task_t task);

/**
 * @brief 台架测试：打开永不报到的假任务，timeout_ms 后停止喂狗，IWDG 随后复位芯片（`wdg test`）。
 * @param timeout_ms 时限（ms），> 0
 *
 * 只用于验证「卡死 → 停止喂狗 → 复位 → 启动时报出卡死任务」整条链路。命令行已在比赛模式下拒绝。
 */
void safety_wdg_arm_test(uint32_t timeout_ms);

/**
 * @brief 各被监视任务距上次报到的时间（ms），命令行 `wdg` 打印用。
 * @param age_ms 输出 WDG_TASK_COUNT 个；不监视的任务填 UINT32_MAX
 *
 * 任意任务可调。
 */
void safety_wdg_ages(uint32_t age_ms[WDG_TASK_COUNT]);

/**
 * @brief 创建 safety 任务。
 *
 * 在 app_start() 里、osKernelStart() 之前调用一次；创建失败（堆不够）进入 Error_Handler()。
 */
void safety_start(void);

/**
 * @brief 当前运行模式。
 * @return MODE_DEBUG 或 MODE_MATCH
 *
 * 只读一个由 safety 任务写的 volatile 枚举（单次 32 位读，Cortex-M4 上原子），
 * 可在任何任务或中断里调用。上电到 safety 任务第一次运行之前返回 MODE_DEBUG。
 */
run_mode_t safety_mode(void);

/**
 * @brief 比赛开始（一键启动）以来的时间。
 * @param elapsed_ms 输出，单位 ms；不在比赛模式时不修改
 * @return 在比赛模式返回 true
 *
 * 可在任何任务里调用，不能在中断里调用（内部读 64 位时间戳）。
 */
bool safety_match_elapsed_ms(uint32_t *elapsed_ms);

/**
 * @brief 请求不经按键进入比赛模式（命令行 `mode match`，台架测试比赛模式锁用；比赛时只用 KEY0）。
 *
 * 只置一个请求标志，由 safety 任务在下一个 1 ms 周期里执行，保证比赛模式锁只有一个写者。
 * 可在任何任务里调用。
 */
void safety_request_match(void);

/**
 * @brief 命令行把关函数（cli_gate_t 形式），按当前模式调用 match_gate_cli()。
 * @param argc 参数个数，含命令名
 * @param argv 参数，argv[0] 是命令名
 * @param ctx  未用
 * @return 允许执行返回 true
 *
 * 可在任何任务里调用。
 */
bool safety_cli_gate(int argc, char *const argv[], void *ctx);

#endif /* SAFETY_TASK_H */
