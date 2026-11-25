/** @file dts_task.c
 * @brief DTS6012M 三向测距诊断。方向见 pinmap.md §2；开流及寄存器见器件手册 §9–11。
 * 年龄从主控处理有效 UART 帧或成功读取 I²C 寄存器起算，不是曝光时标；仅供台架核线。
 */
#include "dts_task.h"
#include "sample_log.h"
#include "time_us.h"

#include <inttypes.h>
#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os.h"
#include "dts_rear.h"
#include "dts_uart.h"
#include "log.h"
#include "main.h"
#include "uart_rx.h"
#include "uart_tx.h"

/* 项目为 1 ms tick；5 ms 轮询低于标称 100 Hz 帧周期。超时与重试为台架策略，不是模组规格。 */
#define DTS_POLL_MS 5u
#define DTS_REAR_PERIOD_MS 20u
#define DTS_STALE_MS 200u
#define DTS_RETRY_MS 1000u
#define DTS_TX_TIMEOUT_MS 10u
#define DTS_CHUNK_BYTES 128u

typedef struct
{
    uint32_t reads;   /**< UART 完整测量帧或 I²C 完整读取次数，含无目标。 */
    uint32_t errors;  /**< 本路的协议或 I/O 失败次数。 */
    uint32_t last_ms; /**< 最近完整读数的主控 tick，单位 ms。 */
    uint16_t mm;
    bool seen, valid;
} dts_sample_t;

typedef struct
{
    dts_uart_parser_t parser;
    uint32_t last_attempt_ms, last_poll_ms;
    bool attempted, receiving, flushing;
} dts_uart_channel_t;

enum { DTS_RIGHT, DTS_LEFT, DTS_REAR, DTS_COUNT };
static const uart_port_t ports[] = {UART_PORT_4, UART_PORT_6};
static const char *const names[] = {"right", "left", "rear"};
static dts_sample_t published[DTS_COUNT];
static StaticTask_t task_storage;
static StackType_t task_stack[384]; /**< 单任务不打印；栈余量留待台架 top 核实。 */

/** @brief 周期处理一路串口，仅在 DTS 任务内调用，不可重入。
 * @param index 物理方向，取 DTS_RIGHT 或 DTS_LEFT。
 * @param now 32 位毫秒 tick，可回绕。
 * @param sample 本方向的任务私有快照。
 */
static void poll_uart(unsigned index, uint32_t now, dts_sample_t *sample)
{
    static dts_uart_channel_t channels[sizeof ports / sizeof ports[0]];
    dts_uart_channel_t *channel = &channels[index];
    uart_port_t port = ports[index];
    uint8_t chunk[DTS_CHUNK_BYTES];
    uint16_t mm;

    // 任务长时间未调度时，队列里的字节无法追溯到达时刻；丢掉积压及此前的半帧。
    if (channel->receiving && now - channel->last_poll_ms >= DTS_STALE_MS)
    {
        channel->flushing = true;
        channel->parser.used = 0;
        sample->valid = false;
    }
    channel->last_poll_ms = now;
    if (now - sample->last_ms >= DTS_STALE_MS)
    {
        sample->valid = false; // 超时后保持失效，防止毫秒计数整圈回绕使旧值再次有效。
    }
    // 单次有界读取，另一方向即使持续输出噪声也有机会被调度。
    size_t count = channel->receiving ? uart_rx_read(port, chunk, sizeof chunk, 0) : 0;
    if (channel->flushing)
    {
        channel->flushing = count == sizeof chunk;
        count = 0;
    }
    for (size_t pos = 0; pos < count; ++pos)
    {
        uint32_t before = channel->parser.errors;
        uint32_t frames = channel->parser.frames;
        bool in_range = dts_uart_feed(&channel->parser, chunk[pos], &mm);
        // 合法无目标帧仍证明模块在线，本次测量立即取代上一次距离。
        if (channel->parser.frames != frames)
        {
            // CRC 正确的整帧仍留在解析缓冲区，下一个字节到达前复制。
            sample_log_capture(index == DTS_RIGHT ? SAMPLE_DTS_RIGHT : SAMPLE_DTS_LEFT,
                               time_us(), channel->parser.frame, sizeof channel->parser.frame);
            sample->last_ms = now;
            sample->seen = true;
            sample->valid = in_range;
            if (in_range)
            {
                sample->mm = mm;
            }
            sample->reads++;
        }
        if (channel->parser.errors != before)
        {
            sample->errors += channel->parser.errors - before;
            sample->valid = false;
        }
    }

    // 完整帧中断才请求开流，掉电或晚启动的单只模块不阻塞其他两路。
    if ((!sample->seen || now - sample->last_ms >= DTS_STALE_MS) &&
        (!channel->attempted || now - channel->last_attempt_ms >= DTS_RETRY_MS))
    {
        channel->attempted = true;
        channel->last_attempt_ms = now;
        channel->receiving = uart_rx_start(port);
        if (!channel->receiving ||
            !uart_tx_send(port, dts_uart_start_frame, sizeof dts_uart_start_frame, DTS_TX_TIMEOUT_MS))
        {
            sample->errors++;
        }
    }
}

/** @brief 周期读取后测距；now 为毫秒 tick，sample 为任务私有状态。不可重入。 */
static void poll_rear(uint32_t now, dts_sample_t *sample)
{
    static bool started, attempted;
    static uint32_t last;
    if (attempted && now - last < (started ? DTS_REAR_PERIOD_MS : DTS_RETRY_MS))
    {
        return;
    }
    attempted = true;
    // 初次识别/启动或故障恢复后等下一周期再读寄存器，避免把开流应答当测量值。
    if (!started)
    {
        started = dts_rear_begin();
        last = osKernelGetTickCount(); // 驱动所需的帧间隔从事务结束起算。
        if (!started)
        {
            sample->errors++;
        }
        return;
    }
    bool ok = dts_rear_read(&sample->mm);
    last = osKernelGetTickCount();
    if (!ok)
    {
        sample->errors++;
        sample->valid = false;
        started = false;
        return;
    }
    sample_log_capture(SAMPLE_DTS_REAR, time_us(), &sample->mm, sizeof sample->mm);
    sample->last_ms = last;
    sample->seen = true;
    // 手册 §2 量程 0.2–20 m；总线应答但超量程时继续读下一次，不重启传感器。
    sample->valid = sample->mm >= 200u && sample->mm <= 20000u;
    sample->reads++;
}

/** @brief 唯一总线读者。argument 未用，任务常驻；快照提交临界区内不做 I/O。 */
static void dts_task(void *argument)
{
    (void)argument;
    static dts_sample_t current[DTS_COUNT];
    for (;;)
    {
        poll_uart(DTS_RIGHT, osKernelGetTickCount(), &current[DTS_RIGHT]);
        poll_uart(DTS_LEFT, osKernelGetTickCount(), &current[DTS_LEFT]);
        poll_rear(osKernelGetTickCount(), &current[DTS_REAR]);
        // 一次发布三路距离，CLI 打印期间采集任务可继续运行。
        taskENTER_CRITICAL();
        for (unsigned dir = 0; dir < DTS_COUNT; ++dir)
        {
            published[dir] = current[dir];
        }
        taskEXIT_CRITICAL();
        osDelay(DTS_POLL_MS);
    }
}

void dts_task_start(void)
{
    static const osThreadAttr_t attr = {
        .name = "dts", .priority = osPriorityBelowNormal, .stack_mem = task_stack,
        .stack_size = sizeof task_stack, .cb_mem = &task_storage, .cb_size = sizeof task_storage,
    };
    if (osThreadNew(dts_task, NULL, &attr) == NULL)
    {
        Error_Handler();
    }
}

uint32_t dts_snapshot_mm(uint16_t mm[3])
{
    // 在同一次发布与同一时钟下判断三路新鲜度；无线任务不访问 UART/I²C。
    taskENTER_CRITICAL();
    uint32_t now = osKernelGetTickCount();
    for (unsigned i = 0; i < DTS_COUNT; ++i)
    {
        const dts_sample_t *s = &published[i];
        mm[i] = s->seen && s->valid && now - s->last_ms < DTS_STALE_MS ? s->mm : UINT16_MAX;
    }
    taskEXIT_CRITICAL();
    return now;
}

cli_result_t dts_cmd(int argc, char *argv[])
{
    (void)argc;
    (void)argv;
    for (unsigned dir = 0; dir < DTS_COUNT; ++dir)
    {
        // 每个方向只在复制快照时进入临界区，串口打印期间允许采集继续。
        taskENTER_CRITICAL();
        dts_sample_t snap = published[dir];
        taskEXIT_CRITICAL();
        uint32_t age = osKernelGetTickCount() - snap.last_ms;
        if (snap.seen && snap.valid && age < DTS_STALE_MS)
        {
            log_printf("dts %s reads=%" PRIu32 " errors=%" PRIu32 " mm=%u age_ms=%" PRIu32 "\r\n",
                       names[dir], snap.reads, snap.errors, (unsigned)snap.mm, age);
        }
        else if (snap.seen)
        {
            log_printf("dts %s reads=%" PRIu32 " errors=%" PRIu32 " %s age_ms=%" PRIu32 "\r\n",
                       names[dir], snap.reads, snap.errors, age >= DTS_STALE_MS ? "stale" : "invalid", age);
        }
        else
        {
            log_printf("dts %s reads=%" PRIu32 " errors=%" PRIu32 " unavailable\r\n",
                       names[dir], snap.reads, snap.errors);
        }
        // 没有收到合法帧时，用 DMA 字节数区分完全无输入和持续收到无法解析的数据。
        if (dir != DTS_REAR)
        {
            uart_rx_stats_t rx;
            uart_rx_get_stats(ports[dir], &rx);
            log_printf("dts_uart %s rx_bytes=%" PRIu32 " dropped_bytes=%" PRIu32
                       " ore=%" PRIu32 " fe=%" PRIu32 " ne=%" PRIu32 "\r\n",
                       names[dir], rx.rx_bytes, rx.dropped_bytes, rx.err_ore, rx.err_fe, rx.err_ne);
        }
    }
    return CLI_OK;
}
