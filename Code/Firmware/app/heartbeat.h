/**
 * @file heartbeat.h
 * @brief 心跳任务：LED0 闪烁表示固件在跑（调试模式 1 Hz，比赛模式 2 Hz）；自检失败时 LED1 常亮。也负责 LED 的手动控制。
 *
 * 依据：Code/Firmware/README.md §1.2：LED0 = PF9、LED1 = PF10，原理图上 LED 阳极接 3V3，
 * 引脚输出低电平才亮。行为要求见 README §8。
 */
#ifndef HEARTBEAT_H
#define HEARTBEAT_H

#include <stdbool.h>

/** 板载状态灯编号 */
typedef enum
{
    LED_ID_0 = 0, /**< LED0（PF9）：心跳 */
    LED_ID_1 = 1, /**< LED1（PF10）：自检失败指示 */
    LED_ID_COUNT, /**< 状态灯个数，不是一个有效编号 */
} led_id_t;

/**
 * @brief 心跳任务入口（osThreadNew 的函数）。
 * @param argument 未使用
 *
 * 每 250 ms 运行一次：LED0 调试模式 1 Hz 闪烁、比赛模式 2 Hz 闪烁；按最近一次自检结果更新 LED1。
 * 比赛模式下忽略 led 命令的手动状态，两个 LED 一律自动控制。
 * 每轮向 safety 任务报到（WDG_TASK_HEARTBEAT）；喂狗由 safety 任务负责（safety/wdg_monitor.h）。
 * 同时调用 time_us64()，保证它每 71 分钟内至少被调用一次（见 time_us.h）。永不返回。
 */
void heartbeat_task(void *argument);

/**
 * @brief 手动设置某个 LED（命令行 led 命令用）。
 * @param led 要设置的灯，LED_ID_0 或 LED_ID_1；其他值忽略
 * @param on  true 点亮，false 熄灭
 *
 * 手动设置后，该 LED 不再由心跳任务自动控制，直到 heartbeat_led_release_all() 或复位。
 * 可在任意任务里调用，不能在中断里调用。
 */
void heartbeat_led_override(led_id_t led, bool on);

/**
 * @brief 把所有 LED 交还给心跳任务自动控制（命令行执行 selftest 时调用，让失败指示重新生效）。
 *
 * 心跳任务在下一个 250 ms 周期里刷新 LED 状态。可在任意任务里调用，不能在中断里调用。
 */
void heartbeat_led_release_all(void);

#endif /* HEARTBEAT_H */
