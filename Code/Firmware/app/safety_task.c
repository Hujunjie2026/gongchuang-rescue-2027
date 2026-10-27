/**
 * @file safety_task.c
 * @brief safety 任务的实现，接口说明和依据见 safety_task.h。
 */
#include "safety_task.h"

#include <inttypes.h>

#include "cmsis_os.h"
#include "iwdg.h"
#include "log.h"
#include "main.h"
#include "motor.h"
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
/** 命令行 `mode match` 的请求标志：别的任务置位，safety 任务清零并执行 */
static volatile bool force_requested;
/** 任务存活监视（各任务写自己的报到时刻，safety 任务读） */
static wdg_monitor_t wdg;

static const osThreadAttr_t safety_attr = {
    .name = "safety",
    .stack_size = SAFETY_STACK_BYTES,
    .priority = osPriorityHigh, // system-design.md §10：safety 优先级「高」
};

/**
 * @brief 刚进入比赛模式时执行一次的动作（见 safety_task.h 的三件事）。
 * @param by_key true = 由 KEY0 触发，false = 由命令行 `mode match` 触发（只影响日志）
 *
 * 只在 safety 任务里调用。
 */
static void on_enter_match(bool by_key)
{
    // 先记时刻再发布模式：别的任务一看到 MODE_MATCH，计时起点就已经有效
    match_start_us = time_us64();
    __DMB(); // 保证上面的 64 位写入在模式发布之前完成（单核下是编译器屏障 + 内存顺序保证）
    published_mode = MODE_MATCH;

    // 人工指令不能延续到比赛中：停掉调试时下发的 motor 定时运行，并让驱动层从此拒绝人工指令
    motor_lock_manual();
    // 台架上可能关过 MaixCAM2 链路和 nRF 链路，比赛必须打开（遥测是比赛中唯一允许的输出）
    vision_link_enable(true);
    (void)telemetry_enable(true);

    log_printf("[safety] MATCH mode (%s); manual commands are now rejected until reset\r\n",
               by_key ? "KEY0" : "cli 'mode match'");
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
    uint32_t next_tick = osKernelGetTickCount();
    uint32_t next_wdg = next_tick;

    for (;;)
    {
        // 按绝对时间排程，采样间隔稳定为 1 ms
        next_tick += SAFETY_PERIOD_MS;
        osDelayUntil(next_tick);

        // KEY0 按下接 GND、开内部上拉（pinmap.md），所以低电平 = 按下
        bool pressed = HAL_GPIO_ReadPin(KEY0_GPIO_Port, KEY0_Pin) == GPIO_PIN_RESET;
        bool entered = false;
        if (match_lock_key_sample(&lock, pressed))
        {
            on_enter_match(true);
            entered = true;
        }

        // 命令行请求：先清标志再执行，请求只生效一次
        if (force_requested)
        {
            force_requested = false;
            if (match_lock_force(&lock))
            {
                on_enter_match(false);
                entered = true;
            }
        }

        // 看门狗：每 WDG_FEED_PERIOD_MS 检查一次
        uint32_t now = osKernelGetTickCount();
        if ((int32_t)(now - next_wdg) >= 0)
        {
            next_wdg = now + WDG_FEED_PERIOD_MS;
            wdg_service(now);
        }

        // on_enter_match 会等日志锁和链路锁，可能耽误几个节拍；osDelayUntil 对已过去的时刻立即返回，
        // 不重新对齐的话接下来会连跑几轮不让出 CPU。所以从当前时刻重新排程
        if (entered)
        {
            next_tick = osKernelGetTickCount();
        }
    }
}

void safety_start(void)
{
    // 先初始化监视状态（带上电宽限），再建任务：别的任务一开始报到，写的就是已初始化的表
    wdg_init(&wdg, osKernelGetTickCount());
    if (osThreadNew(safety_task, NULL, &safety_attr) == NULL)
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

void safety_request_match(void)
{
    force_requested = true;
}

bool safety_cli_gate(int argc, char *const argv[], void *ctx)
{
    (void)ctx;
    return match_gate_cli(published_mode, argc, argv);
}
