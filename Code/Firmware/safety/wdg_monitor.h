/**
 * @file wdg_monitor.h
 * @brief 任务存活监视（纯逻辑）：各关键任务定期「报到」，safety 任务只在全部按时报到时才喂独立看门狗。模块前缀 wdg_。
 *
 * 依据：Docs/plan/system-design.md §10（safety 任务负责看门狗）；IWDG 超时 1.02–2.82 s（Core/Src/iwdg.c，
 * fLSI 17–47 kHz）。以前由 heartbeat 任务无条件喂狗，只能证明调度器在跑；改成这里的规则后，
 * 任何一个被监视的任务卡死超过它的时限，safety 就停止喂狗，IWDG 在 1.02–2.82 s 后复位芯片。
 *
 * 用法：
 *   - safety 任务上电时 wdg_init(now)，之后每 WDG_FEED_PERIOD_MS 调 wdg_first_stalled(now)，返回 -1 才喂狗；
 *   - 被监视的任务在主循环里（以及任何可能超过时限的阻塞等待里）调 wdg_checkin(task, now)。
 * 时间单位 ms，用系统节拍（osKernelGetTickCount），32 位回绕用有符号差处理。
 * 并发：每个任务只写自己那一格 last_ms（32 位对齐写在 Cortex-M4 上是原子的），safety 只读；
 * 读到「上一次」的值最多让判定晚一个喂狗周期，不会误判。不依赖 HAL，电脑端有测试（tests/test_wdg_monitor.c）。
 */
#ifndef WDG_MONITOR_H
#define WDG_MONITOR_H

#include <stdbool.h>
#include <stdint.h>

/** 被监视的任务 */
typedef enum
{
    WDG_TASK_TELEMETRY = 0, /**< nRF 遥测（主循环 ≤ 50 ms 一轮） */
    WDG_TASK_VISION,        /**< MaixCAM2 链路（主循环 ≤ 10 ms 一轮） */
    WDG_TASK_IMU,           /**< BMI323（在线 10 ms 一轮，离线 500 ms 重试） */
    WDG_TASK_TOF,           /**< SEN0628（66 ms 一轮；设模式应答最长等 1 s） */
    WDG_TASK_HEARTBEAT,     /**< 心跳 LED（250 ms 一轮） */
    WDG_TASK_TEST,          /**< 台架测试用的假任务：`wdg test` 打开后永不报到，用来验证复位链路 */
    WDG_TASK_COUNT
} wdg_task_t;

/** safety 任务检查与喂狗的周期（ms）：远小于 IWDG 最短超时 1.02 s */
#define WDG_FEED_PERIOD_MS 100u
/** 上电宽限（ms）：任务创建后要等自检（telemetry 最多等 2 s）才进主循环，这段时间不算卡死 */
#define WDG_BOOT_GRACE_MS 3000u

/** 监视状态 */
typedef struct
{
    volatile uint32_t last_ms[WDG_TASK_COUNT]; /**< 每个任务最近一次报到的时刻 */
    uint32_t timeout_ms[WDG_TASK_COUNT];       /**< 每个任务的时限；0 = 不监视 */
} wdg_monitor_t;

/**
 * @brief 初始化：除 WDG_TASK_TEST 外全部开始监视，报到时刻记为 now + WDG_BOOT_GRACE_MS（上电宽限）。
 * @param m   监视状态
 * @param now 当前时刻（ms）
 *
 * 各任务时限见 wdg_monitor.c 的表。只在 safety 任务启动时调一次。
 */
void wdg_init(wdg_monitor_t *m, uint32_t now);

/**
 * @brief 任务报到。
 * @param m    监视状态
 * @param task 任务
 * @param now  当前时刻（ms）
 *
 * 只写一个 32 位字，可在任何任务里调用（不能在中断里调用没有限制，但没有意义）。
 */
void wdg_checkin(wdg_monitor_t *m, wdg_task_t task, uint32_t now);

/**
 * @brief 打开台架测试用的假任务（`wdg test`）：从 now 起开始监视，永不报到，超时后停止喂狗。
 * @param m          监视状态
 * @param now        当前时刻（ms）
 * @param timeout_ms 时限（ms），> 0
 */
void wdg_arm_test(wdg_monitor_t *m, uint32_t now, uint32_t timeout_ms);

/**
 * @brief 找第一个超过时限没报到的任务。
 * @param m   监视状态
 * @param now 当前时刻（ms）
 * @return 任务编号（wdg_task_t）；全部按时返回 -1
 *
 * 判定：(int32_t)(now − last_ms) > timeout_ms；last_ms 在未来（上电宽限内）时差为负，不算超时。
 */
int wdg_first_stalled(const wdg_monitor_t *m, uint32_t now);

/**
 * @brief 任务编号转名字（日志、命令行用）。
 * @param task 任务编号
 * @return 静态字符串；越界返回 "?"
 */
const char *wdg_task_name(int task);

#endif /* WDG_MONITOR_H */
