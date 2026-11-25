/**
 * @file safety_task.c
 * @brief safety 任务的实现，接口说明和依据见 safety_task.h。
 */
#include "safety_task.h"

#include <inttypes.h>

#include "cmsis_os.h"
#include "FreeRTOS.h"
#include "task.h"
#include "iwdg.h"
#include "log.h"
#include "main.h"
#include "motor.h"
#include "route_test.h"
#include "sysboot.h"
#include "telemetry.h"
#include "time_us.h"
#include "vision_link.h"

/** 任务周期（ms = 节拍数，configTICK_RATE_HZ = 1000）：pinmap.md 要求一键启动按键轮询 ≥ 1 kHz，
 *  match_lock 的阈值也按 1 次采样 = 1 ms 定义 */
#define SAFETY_PERIOD_MS 1u
/** 任务栈：进入比赛模式时打印一行日志（log_printf 约 288 B + vsnprintf 0.5–1 KB，见 app.c 的估算），
 *  其余时间只读 GPIO，512 个字（2 KB）够用 */
#define SAFETY_STACK_BYTES (512u * 4u)
/** 1 ms = 1000 µs */
#define US_PER_MS 1000u

/** 比赛模式锁的唯一实例，只由 safety 任务读写 */
static match_lock_t lock;
/** 对外发布的模式；safety 任务写，任何上下文读 */
static volatile run_mode_t published_mode = MODE_DEBUG;
/** 进入比赛模式的时刻（TIM2 64 位 µs）；published_mode 变为 MODE_MATCH 之前写好 */
static volatile uint64_t match_start_us;
/** 任务存活监视（各任务写自己的报到时刻，safety 任务读） */
static wdg_monitor_t wdg;

// 恢复视觉链路或打印时可能等互斥锁，独立的一次性任务避免阻塞 KEY1 的 1 ms 采样。
static StaticTask_t match_notice_cb;
static StackType_t match_notice_stack[512];
static osThreadId_t match_notice_thread;
static const osThreadAttr_t match_notice_attr = {
    .name = "match_notice", .priority = osPriorityLow, .stack_mem = match_notice_stack,
    .stack_size = sizeof match_notice_stack, .cb_mem = &match_notice_cb, .cb_size = sizeof match_notice_cb,
};

/** @brief 首次 KEY0 锁存后恢复链路并打印通知。unused 无单位、未使用；独立任务只执行一次。 */
static void match_notice(void *unused)
{
    (void)unused;
    (void)osThreadFlagsWait(1u, osFlagsWaitAny, osWaitForever);
    vision_link_enable(true);
    (void)telemetry_enable(true);
    log_printf("[safety] MATCH mode (KEY0); manual drive locked until reset\r\n");
    osThreadExit();
}

static const osThreadAttr_t safety_attr = {
    .name = "safety",
    .stack_size = SAFETY_STACK_BYTES,
    .priority = osPriorityHigh, // system-design.md §10：safety 优先级「高」
};

/**
 * @brief 刚进入比赛模式时执行一次的动作（见 safety_task.h 的三件事）。
 *
 * 只在 safety 任务里调用。
 */
static void on_enter_match(void)
{
    // 先记时刻再发布模式：别的任务一看到 MODE_MATCH，计时起点就已经有效
    match_start_us = time_us64();
    __DMB(); // 保证上面的 64 位写入在模式发布之前完成（单核下是编译器屏障 + 内存顺序保证）
    published_mode = MODE_MATCH;

    // 人工指令不能延续到比赛中：停掉调试时下发的 motor 定时运行，并让驱动层从此拒绝人工指令
    motor_lock_manual();
    route_test_key_start(); // 入队只留本地预置 START；已运行的路线保持原时钟和所有权。
    (void)osThreadFlagsSet(match_notice_thread, 1u); // 保留首次入赛通知，按键任务不等日志或链路。
}

/**
 * @brief 每 WDG_FEED_PERIOD_MS 检查一次：全部任务按时报到才喂独立看门狗；有任务卡死就停止喂狗。
 * @param now 当前节拍（ms）
 *
 * 停止喂狗后 IWDG 在 1.02–2.82 s 内复位芯片（Core/Src/iwdg.c）。一旦判定卡死就锁存、永不再喂：
 * 超时本身就是故障，即使那个任务随后又报到也照样复位，这样 .noinit 里的记录和「一定会复位」保持一致。
 * 卡死的任务编号先写进 .noinit，复位后启动信息里打印出来；日志只打一次（可能来不及发完，不依赖它；
 * 这时 log_printf 若阻塞了本任务，反正也不再喂狗，复位照样发生）。只在 safety 任务里调用。
 */
static void wdg_service(uint32_t now)
{
    static bool latched;
    int stalled = latched ? -1 : wdg_first_stalled(&wdg, now);
    // 没有锁存且全部按时：喂狗（重装计数器，RM0090 §19.3.2 写 KR = 0xAAAA）
    if (!latched && stalled < 0)
    {
        HAL_IWDG_Refresh(&hiwdg);
        return;
    }
    // 第一次发现卡死：锁存、记录、打印一次，之后不再喂狗，等 IWDG 复位
    if (!latched)
    {
        latched = true;
        sysboot_wdg_note_set((uint32_t)stalled);
        log_printf("[safety] task '%s' stalled, watchdog feeding stopped (reset within 3 s)\r\n",
                   wdg_task_name(stalled));
    }
}

/**
 * @brief safety 任务主体：每 1 ms 采样一次 KEY0，推进比赛模式锁；每 100 ms 检查任务存活并喂狗。
 * @param argument 未用
 *
 * 永不返回。
 */
static void safety_task(void *argument)
{
    (void)argument;
    match_lock_init(&lock);
    (void)match_lock_stop_sample(&lock, true); // 开机先确认 KEY1 稳定释放才开放启动。
    uint32_t next_tick = osKernelGetTickCount();
    uint32_t next_wdg = next_tick;

    for (;;)
    {
        // 按绝对时间排程，采样间隔稳定为 1 ms
        next_tick += SAFETY_PERIOD_MS;
        osDelayUntil(next_tick);

        // 原理图第 1 页：K1 接 PB8/GND；同拍先处理停止，再判断启动。
        bool was_held = lock.stop_held;
        bool held = match_lock_stop_sample(&lock, HAL_GPIO_ReadPin(KEY1_GPIO_Port, KEY1_Pin) == GPIO_PIN_RESET);
        if (held != was_held)
            route_test_key_stop(held);
        // K0 接 PB9/GND，稳定松手时启动。
        bool pressed = HAL_GPIO_ReadPin(KEY0_GPIO_Port, KEY0_Pin) == GPIO_PIN_RESET;
        bool start = match_lock_key_sample(&lock, pressed);
        bool entered = start && published_mode != MODE_MATCH;
        if (entered)
        {
            on_enter_match();
        }
        else if (start)
            route_test_key_start(); // 已锁存时的独立按放不重设比赛时钟。

        // 看门狗：每 WDG_FEED_PERIOD_MS 检查一次
        uint32_t now = osKernelGetTickCount();
        if ((int32_t)(now - next_wdg) >= 0)
        {
            next_wdg = now + WDG_FEED_PERIOD_MS;
            wdg_service(now);
        }

        // 漏拍时从实时时刻继续消抖，禁止同一个 GPIO 电平用连续补采凑满阈值。
        next_tick = osKernelGetTickCount();
    }
}

void safety_start(void)
{
    route_test_key_stop(true); // 首次采样前也禁止无线 START 越过实体停止键。
    // 先初始化监视状态（带上电宽限），再建任务：别的任务一开始报到，写的就是已初始化的表
    wdg_init(&wdg, osKernelGetTickCount());
    match_notice_thread = osThreadNew(match_notice, NULL, &match_notice_attr);
    if (match_notice_thread == NULL || osThreadNew(safety_task, NULL, &safety_attr) == NULL)
    {
        Error_Handler();
    }
}

void safety_wdg_checkin(wdg_task_t task)
{
    wdg_checkin(&wdg, task, osKernelGetTickCount());
}

void safety_wdg_arm_test(uint32_t timeout_ms)
{
    wdg_arm_test(&wdg, osKernelGetTickCount(), timeout_ms);
}

void safety_wdg_ages(uint32_t age_ms[WDG_TASK_COUNT])
{
    uint32_t now = osKernelGetTickCount();
    // 宽限期内报到时刻在未来，年龄按 0 显示
    for (int i = 0; i < (int)WDG_TASK_COUNT; i++)
    {
        int32_t age = (int32_t)(now - wdg.last_ms[i]);
        age_ms[i] = (wdg.timeout_ms[i] == 0u) ? UINT32_MAX : (age > 0 ? (uint32_t)age : 0u);
    }
}

run_mode_t safety_mode(void)
{
    return published_mode;
}

bool safety_match_elapsed_ms(uint32_t *elapsed_ms)
{
    if (published_mode != MODE_MATCH)
    {
        return false;
    }
    // 64 位起点由 safety 任务在发布模式之前写好且之后不再变化，这里读到的一定是完整值
    *elapsed_ms = (uint32_t)((time_us64() - match_start_us) / US_PER_MS);
    return true;
}

bool safety_cli_gate(int argc, char *const argv[], void *ctx)
{
    (void)ctx;
    return match_gate_cli(published_mode, argc, argv);
}
