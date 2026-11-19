/**
 * @file sys_cmd.c
 * @brief 命令行 `top` 的实现，接口说明见 sys_cmd.h。
 */
#include "sys_cmd.h"

#include <inttypes.h>
#include <string.h>

#include "FreeRTOS.h"
#include "cmsis_os.h"
#include "log.h"
#include "params.h"
#include "safety_task.h"
#include "sysboot.h"
#include "task.h"
#include "time_us.h"

/** 快照能容纳的任务数：目前 10 个（含空闲、定时器任务），留余量 */
#define TOP_MAX_TASKS 16u
/** 统计窗口范围（ms） */
#define TOP_MS_DEFAULT 1000
#define TOP_MS_MIN 100
#define TOP_MS_MAX 10000
/** 1 秒 = 1000000 µs */
#define US_PER_S 1000000u
/** 千分比：CPU 占用按 0.1% 打印 */
#define PERMILLE 1000u

/**
 * @brief 在快照里按任务句柄找一个任务。
 * @param a 快照
 * @param n 快照里的任务数
 * @param h 句柄
 * @return 找到返回下标，找不到返回 -1
 */
static int find_task(const TaskStatus_t *a, UBaseType_t n, TaskHandle_t h)
{
    for (UBaseType_t i = 0; i < n; i++)
    {
        if (a[i].xHandle == h)
        {
            return (int)i;
        }
    }
    return -1;
}

cli_result_t sys_cmd_top(int argc, char *argv[])
{
    // 两份快照放静态区（每份 16 × 36 字节），只有命令行任务调用
    static TaskStatus_t before[TOP_MAX_TASKS];
    static TaskStatus_t after[TOP_MAX_TASKS];
    int32_t ms = TOP_MS_DEFAULT;
    if (argc == 2 && !cli_parse_i32(argv[1], TOP_MS_MIN, TOP_MS_MAX, &ms))
    {
        log_printf("usage: top [ms %d..%d]\r\n", TOP_MS_MIN, TOP_MS_MAX);
        return CLI_ERR_HANDLER;
    }

    // 两次快照：运行时间计数（µs）之差就是窗口内每个任务用掉的 CPU 时间
    uint32_t total0 = 0;
    uint32_t total1 = 0;
    UBaseType_t n0 = uxTaskGetSystemState(before, TOP_MAX_TASKS, &total0);
    osDelay((uint32_t)ms);
    UBaseType_t n1 = uxTaskGetSystemState(after, TOP_MAX_TASKS, &total1);
    uint32_t window = total1 - total0; // 无符号减法，TIM2 回绕也对
    if (window == 0u)
    {
        window = 1u;
    }

    // 一行一个任务：名字、优先级、CPU（0.1%）、栈最少剩余（字节）
    uint32_t idle_pm = 0;
    log_printf("task          prio   cpu%%  stack_free_min_B\r\n");
    for (UBaseType_t i = 0; i < n1; i++)
    {
        int j = find_task(before, n0, after[i].xHandle);
        uint32_t run = (j >= 0) ? after[i].ulRunTimeCounter - before[j].ulRunTimeCounter : 0u;
        uint32_t pm = (uint32_t)(((uint64_t)run * PERMILLE + window / 2u) / window);
        // 空闲任务按名字认（FreeRTOS 默认名 configIDLE_TASK_NAME = "IDLE"；没开 INCLUDE_xTaskGetIdleTaskHandle）
        if (strcmp(after[i].pcTaskName, "IDLE") == 0)
        {
            idle_pm = pm;
        }
        log_printf("%-12s %5u %4" PRIu32 ".%" PRIu32 "  %6" PRIu32 "\r\n", after[i].pcTaskName,
                   (unsigned)after[i].uxCurrentPriority, pm / 10u, pm % 10u,
                   (uint32_t)after[i].usStackHighWaterMark * (uint32_t)sizeof(StackType_t));
    }
    // 汇总：CPU 负载 = 100% − 空闲；堆余量和历史最小值；复位原因与看门狗复位次数
    uint32_t load = (idle_pm <= PERMILLE) ? PERMILLE - idle_pm : 0u;
    uint64_t up = time_us64();
    log_printf("cpu_load=%" PRIu32 ".%" PRIu32 "%% window_ms=%" PRId32 " tasks=%u heap_free=%u heap_min=%u"
               " uptime_s=%" PRIu32 " reset=%s iwdg_resets=%" PRIu32 "\r\n",
               load / 10u, load % 10u, ms, (unsigned)n1, (unsigned)xPortGetFreeHeapSize(),
               (unsigned)xPortGetMinimumEverFreeHeapSize(), (uint32_t)(up / US_PER_S), sysboot_reset_cause(),
               sysboot_iwdg_resets());
    return CLI_OK;
}

cli_result_t sys_cmd_wdg(int argc, char *argv[])
{
    // test：打开假任务，等它触发复位
    if (argc == 2 && strcmp(argv[1], "test") == 0)
    {
        log_printf("wdg test: fake task never checks in; feeding stops in %u ms, IWDG resets 1.02-2.82 s later\r\n",
                   (unsigned)SYS_CMD_WDG_TEST_MS);
        safety_wdg_arm_test(SYS_CMD_WDG_TEST_MS);
        return CLI_OK;
    }
    if (argc != 1)
    {
        log_printf("usage: wdg [test]\r\n");
        return CLI_ERR_HANDLER;
    }
    // 不带参数：每个任务距上次报到多久（不监视的显示 off）
    uint32_t age[WDG_TASK_COUNT];
    safety_wdg_ages(age);
    for (int i = 0; i < (int)WDG_TASK_COUNT; i++)
    {
        if (age[i] == UINT32_MAX)
        {
            log_printf("wdg %-11s off\r\n", wdg_task_name(i));
        }
        else
        {
            log_printf("wdg %-11s age_ms=%" PRIu32 "\r\n", wdg_task_name(i), age[i]);
        }
    }
    int note = sysboot_wdg_note();
    log_printf("wdg reset=%s iwdg_resets=%" PRIu32 " last_stalled=%s\r\n", sysboot_reset_cause(),
               sysboot_iwdg_resets(), note >= 0 ? wdg_task_name(note) : "none");
    return CLI_OK;
}

/**
 * @brief 解析参数编号：十进制或 0x 开头的十六进制。
 * @param s   字符串
 * @param out 输出
 * @return 合法（0..65535）返回 true
 */
static bool parse_param_id(const char *s, uint16_t *out)
{
    int32_t v = 0;
    uint8_t b[2];
    size_t n = 0;
    // 0x 开头：后面 4 位十六进制（cli_parse_hex 要求偶数位，高字节在前）
    if (s[0] == '0' && (s[1] == 'x' || s[1] == 'X'))
    {
        if (!cli_parse_hex(&s[2], b, sizeof b, &n) || n != 2u)
        {
            return false;
        }
        *out = (uint16_t)((b[0] << 8) | b[1]);
        return true;
    }
    if (!cli_parse_i32(s, 0, 65535, &v))
    {
        return false;
    }
    *out = (uint16_t)v;
    return true;
}

cli_result_t sys_cmd_param(int argc, char *argv[])
{
    // 不带参数：列表
    if (argc == 1)
    {
        uint32_t n = 0;
        const param_def_t *d = params_table(&n);
        uint32_t seq = 0;
        int sector = -1;
        params_store_info(&seq, &sector);
        for (uint32_t i = 0; i < n; i++)
        {
            int32_t v = 0;
            (void)params_get(d[i].id, &v);
            log_printf("param 0x%04X %-14s value=%" PRId32 " default=%" PRId32 " range=%" PRId32 "..%" PRId32 " %s\r\n",
                       d[i].id, d[i].name, v, d[i].def, d[i].min, d[i].max, d[i].writable ? "rw" : "ro");
        }
        log_printf("param store seq=%" PRIu32 " sector=%s\r\n", seq,
                   sector == 0 ? "A" : (sector == 1 ? "B" : "none"));
        return CLI_OK;
    }
    // set <id> <value>
    uint16_t id = 0;
    int32_t value = 0;
    if (argc == 4 && strcmp(argv[1], "set") == 0 && parse_param_id(argv[2], &id) &&
        cli_parse_i32(argv[3], INT32_MIN, INT32_MAX, &value))
    {
        static const char *const why[] = {"ok", "unknown id", "read-only", "?", "out of range", "match locked"};
        params_result_t r = params_set(id, value);
        const char *reason = (unsigned)r < sizeof why / sizeof why[0] ? why[r] : "?";
        log_printf("param set 0x%04X = %" PRId32 ": %s\r\n", id, value, reason);
        return r == PARAMS_OK ? CLI_OK : CLI_ERR_HANDLER;
    }
    // save / load / defaults
    if (argc == 2 && strcmp(argv[1], "save") == 0)
    {
        uint32_t t0 = time_us();
        bool ok = params_save();
        log_printf("param save %s (%" PRIu32 " ms)\r\n", ok ? "ok" : "FAILED", (time_us() - t0) / 1000u);
        return ok ? CLI_OK : CLI_ERR_HANDLER;
    }
    if (argc == 2 && strcmp(argv[1], "load") == 0)
    {
        bool ok = params_load();
        log_printf("param load: %s\r\n", ok ? "record found" : "not applied, current values kept");
        return ok ? CLI_OK : CLI_ERR_HANDLER;
    }
    if (argc == 2 && strcmp(argv[1], "defaults") == 0)
    {
        if (!params_reset_defaults())
        {
            log_printf("param defaults: match locked\r\n");
            return CLI_ERR_HANDLER;
        }
        log_printf("param defaults restored in RAM ('param save' to persist)\r\n");
        return CLI_OK;
    }
    log_printf("usage: param [set <id> <value> | save | load | defaults]\r\n");
    return CLI_ERR_HANDLER;
}
