/**
 * @file wdg_monitor.c
 * @brief 任务存活监视的实现，接口说明见 wdg_monitor.h。
 */
#include "wdg_monitor.h"

/**
 * 各任务的时限（ms）。取「主循环最长一轮 + 最长一次阻塞」再留余量，又不能太长：
 * 卡死后最晚 时限 + 喂狗周期 + IWDG 超时（≤ 2.82 s）复位。
 *   telemetry 1000：一轮 ≤ 50 ms，单包发送 ≤ 30 ms；吞吐量测试（最长 10 s）循环里每包报到。
 *   vision    1000：一轮 ≤ 10 ms（uart_rx_read 等 2 ms + 发送 ≤ 3 ms × 3）。
 *   imu       1000：离线重试 500 ms + 识别配置约 60 ms。
 *   tof       2000：设模式应答最长等 1 s（SEN0628_MODE_TIMEOUT_MS）+ 分块读；设模式后 5 s 等待分段报到。
 *   heartbeat 1000：一轮 250 ms。
 */
static const uint32_t default_timeout_ms[WDG_TASK_COUNT] = {
    [WDG_TASK_TELEMETRY] = 1000u, [WDG_TASK_VISION] = 1000u, [WDG_TASK_IMU] = 1000u,
    [WDG_TASK_TOF] = 2000u,       [WDG_TASK_HEARTBEAT] = 1000u, [WDG_TASK_TEST] = 0u,
};

static const char *const names[WDG_TASK_COUNT] = {
    [WDG_TASK_TELEMETRY] = "telemetry", [WDG_TASK_VISION] = "vision_link", [WDG_TASK_IMU] = "imu",
    [WDG_TASK_TOF] = "tof",             [WDG_TASK_HEARTBEAT] = "heartbeat",  [WDG_TASK_TEST] = "test",
};

void wdg_init(wdg_monitor_t *m, uint32_t now)
{
    // 报到时刻放在宽限期末尾：任务还没进主循环时差为负，不会被判超时
    for (int i = 0; i < (int)WDG_TASK_COUNT; i++)
    {
        m->timeout_ms[i] = default_timeout_ms[i];
        m->last_ms[i] = now + WDG_BOOT_GRACE_MS;
    }
}

void wdg_checkin(wdg_monitor_t *m, wdg_task_t task, uint32_t now)
{
    if ((unsigned)task < (unsigned)WDG_TASK_COUNT)
    {
        m->last_ms[task] = now;
    }
}

void wdg_arm_test(wdg_monitor_t *m, uint32_t now, uint32_t timeout_ms)
{
    // 先写报到时刻再写时限：safety 任务在两步之间读到的也是一致的（时限 0 = 不监视）
    m->last_ms[WDG_TASK_TEST] = now;
    m->timeout_ms[WDG_TASK_TEST] = timeout_ms;
}

int wdg_first_stalled(const wdg_monitor_t *m, uint32_t now)
{
    // 有符号差：节拍计数 49.7 天回绕一次也能正确比较；宽限期内 last 在未来，差为负
    for (int i = 0; i < (int)WDG_TASK_COUNT; i++)
    {
        if (m->timeout_ms[i] != 0u && (int32_t)(now - m->last_ms[i]) > (int32_t)m->timeout_ms[i])
        {
            return i;
        }
    }
    return -1;
}

const char *wdg_task_name(int task)
{
    return (task >= 0 && task < (int)WDG_TASK_COUNT) ? names[task] : "?";
}
