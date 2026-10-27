/**
 * @file heartbeat.c
 * @brief 心跳任务的实现，接口说明见 heartbeat.h。
 */
#include "heartbeat.h"

#include "cmsis_os.h"
#include "iwdg.h"
#include "main.h"
#include "safety_task.h"
#include "selftest.h"
#include "time_us.h"

/** 任务周期（ms，也是节拍数：configTICK_RATE_HZ = 1000，1 节拍 = 1 ms）。
 *  比赛模式每个周期翻转一次 LED0（亮 250 + 灭 250 = 2 Hz），调试模式每 2 个周期翻转一次（1 Hz），
 *  站在车旁一眼就能分清模式 */
#define HEARTBEAT_PERIOD_MS 250u
/** 调试模式下 LED0 每隔几个周期翻转一次：2 × 250 ms = 500 ms 半周期 = 1 Hz */
#define HEARTBEAT_DEBUG_DIVIDER 2u

/** LED 点亮时的引脚电平：阳极接 3V3，低电平亮（README §1.2） */
#define LED_ON_LEVEL GPIO_PIN_RESET
/** LED 熄灭时的引脚电平 */
#define LED_OFF_LEVEL GPIO_PIN_SET

/** true 表示该 LED 已被 led 命令接管，心跳任务不再改它；按 led_id_t 编号 */
static volatile bool manual[LED_ID_COUNT];

/**
 * @brief 设置 LED 亮灭。
 * @param led LED_ID_0（PF9）或 LED_ID_1（PF10）
 * @param on  true 点亮
 *
 * HAL_GPIO_WritePin 写的是 BSRR 寄存器（单次写、原子），多个任务同时调用也不会相互破坏。
 */
static void led_write(led_id_t led, bool on)
{
    GPIO_PinState level = on ? LED_ON_LEVEL : LED_OFF_LEVEL;
    if (led == LED_ID_0)
    {
        HAL_GPIO_WritePin(LED0_GPIO_Port, LED0_Pin, level);
    }
    else
    {
        HAL_GPIO_WritePin(LED1_GPIO_Port, LED1_Pin, level);
    }
}

void heartbeat_led_override(led_id_t led, bool on)
{
    if (led != LED_ID_0 && led != LED_ID_1)
    {
        return;
    }
    // 先接管再写，避免心跳任务在两步之间把刚写的状态又改回去
    manual[led] = true;
    led_write(led, on);
}

void heartbeat_led_release_all(void)
{
    for (int i = 0; i < LED_ID_COUNT; i++)
    {
        manual[i] = false;
    }
}

void heartbeat_task(void *argument)
{
    (void)argument;
    bool led0_on = false;
    uint32_t cycle = 0;
    uint32_t next_tick = osKernelGetTickCount();

    for (;;)
    {
        // 按绝对时间排程（osDelayUntil），周期不会因为循环体耗时而越拖越长
        next_tick += HEARTBEAT_PERIOD_MS;
        osDelayUntil(next_tick);
        cycle++;

        // 比赛模式下忽略 led 命令的手动状态（调试时留下的、或把关之后才切换模式的竞争中写入的），
        // 两个 LED 一律自动控制，模式指示不会被盖住
        bool match = safety_mode() == MODE_MATCH;

        // LED0：心跳闪烁，证明调度器和本任务都在跑；比赛模式 2 Hz，调试模式 1 Hz
        if (match || cycle % HEARTBEAT_DEBUG_DIVIDER == 0)
        {
            led0_on = !led0_on;
        }
        if (match || !manual[LED_ID_0])
        {
            led_write(LED_ID_0, led0_on);
        }

        // LED1：自检失败时常亮；未运行或通过时熄灭
        if (match || !manual[LED_ID_1])
        {
            led_write(LED_ID_1, selftest_last_result() == SELFTEST_FAIL);
        }

        // 顺带推进 64 位时间戳的回绕检测（要求 71 分钟内至少调用一次，这里每 250 ms 一次）
        (void)time_us64();

        // 临时喂狗：IWDG 最短超时 1.02 s（Core/Src/iwdg.c），这里每 250 ms 喂一次。
        // 只能证明「调度器和本任务还在跑」，证明不了别的任务没卡死。
        // TODO(胡珺杰): 第 7 项 safety 任务实现后删掉这里，改为「各关键任务都按时报到才喂狗」
        HAL_IWDG_Refresh(&hiwdg);
    }
}
