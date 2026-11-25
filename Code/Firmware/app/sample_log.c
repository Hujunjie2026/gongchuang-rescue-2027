/** @file sample_log.c
 * @brief 多生产者、单写者的单轮记录，介质格式见 sample_log.h、run_store.c。
 * TIM6 也会写入，短临界区仅保护游标及一次至多 128 B 的复制。TF 文件仅由独立任务写入。
 */
#include "sample_log.h"
#include "run_store.h"
#include "tf_archive.h"
#include "time_us.h"
#include "main.h"
#include "cmsis_os2.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>

enum { BLOCK_HEADER = 6, EVENT_HEADER = 6, WAKE = 1 };
/* 只有这份 CPU 队列放 CCM，块头/有效字节/填充均在交给文件层前写好。 */
#if defined(__arm__) || defined(__thumb__)
__attribute__((section(".sample_queue"), aligned(4)))
#endif
static uint8_t pages[SAMPLE_LOG_QUEUE_BLOCKS][RUN_STORE_BLOCK_SIZE];
/* 无符号差仅表示队列内最多 256 块；计数回绕不会引入介质容量或时长上限。 */
static uint32_t sealed, written;
static uint8_t used;
static bool accepting, stop_requested, open_file, close_requested, writer_done, write_failed;
static uint8_t cut_flags, finish_flags;
static uint64_t end_mono_us; /* 本轮所有生产入口关闭时锁存，写者排队时间不计入。 */
static volatile uint8_t media_state;
uint8_t sample_log_media_state(void)
{
    return media_state;
}
void sample_log_idle_media(uint8_t state)
{
    media_state = state;
}
static osThreadId_t writer;
static StaticTask_t writer_cb;
static StackType_t writer_stack[1024]; /* 包含 FatFs、分段事务及 SDIO 调用栈。 */

/** @brief 保留原中断状态；所有上下文均可调用，禁止在屏蔽期间做 I/O。 */
static uint32_t lock(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    return mask;
}

/** @brief 发布当前非空块；调用者持有临界区，块尾填充由写任务处理。 */
static void seal(void)
{
    if (used)
    {
        pages[sealed % SAMPLE_LOG_QUEUE_BLOCKS][4] = used;
        ++sealed;
        used = 0;
    }
}

/** @brief 锁存首个完全停止接收的时刻；调用者已关中断，可来自 TIM6。不访问 RTC 或 RTOS。 */
static void request_close(void)
{
    accepting = false;
    if (!close_requested)
    {
        end_mono_us = time_us64();
        close_requested = true;
    }
}

bool sample_log_capture(sample_type_t type, uint32_t t_us, const void *data, uint8_t n)
{
    static const uint8_t lengths[] = {0, 11, 12, 128, 23, 23, 2, 8, 8, 64, 2};
    if (!data || (unsigned)type >= sizeof lengths || !n || n != lengths[type])
        return false;
    uint32_t mask = lock();
    if (accepting && (!stop_requested || type == SAMPLE_ROUTE))
    {
        if ((unsigned)used + BLOCK_HEADER + EVENT_HEADER + n > RUN_STORE_BLOCK_SIZE)
            seal();
        if (sealed - written >= SAMPLE_LOG_QUEUE_BLOCKS)
        {
            // 首次拒收后保持连续前缀。路线继续执行，截断原因交写任务持久化。
            request_close();
            cut_flags |= RUN_END_BACKPRESSURE;
            media_state = SAMPLE_MEDIA_BACKPRESSURE;
        }
        else
        {
            uint8_t *p = pages[sealed % SAMPLE_LOG_QUEUE_BLOCKS] + BLOCK_HEADER + used;
            p[0] = (uint8_t)type;
            p[1] = n;
            memcpy(p + 2, &t_us, sizeof t_us); /* STM32 小端，无对齐要求。 */
            memcpy(p + EVENT_HEADER, data, n);
            used += EVENT_HEADER + n;
        }
    }
    bool ok = accepting && (!stop_requested || type == SAMPLE_ROUTE);
    __set_PRIMASK(mask);
    return ok;
}

bool sample_log_route(const uint8_t data[64])
{
    // 路线的驱动、时限和停车由路线控制器决定；存储不可用/截断通过独立介质状态上报。
    (void)sample_log_capture(SAMPLE_ROUTE, time_us(), data, 64);
    return true;
}

/** @brief 独占写者推进一个完整块，或在排空后自动封轮；仅任务上下文。 */
static bool drain_one(void)
{
    uint32_t mask = lock();
    bool pending = !writer_done && !write_failed && written != sealed;
    bool close = !writer_done && close_requested && !pending;
    uint8_t flags = cut_flags | finish_flags;
    uint8_t *page = pages[written % SAMPLE_LOG_QUEUE_BLOCKS];
    __set_PRIMASK(mask);
    if (close)
    {
        // 满卡与写错后只对已持久前缀封存；文件层负责清理本次未完整提交的尾块。
        if (cut_flags)
            (void)tf_archive_mark_cut(cut_flags);
        // close_requested 发布后端点只读，下一轮须等 writer_done 才能开始。
        bool ok = tf_archive_finish_at(flags, end_mono_us);
        mask = lock();
        if (!ok && media_state != SAMPLE_MEDIA_FULL)
            media_state = SAMPLE_MEDIA_IO;
        else if (ok && media_state == SAMPLE_MEDIA_WRITING)
            media_state = SAMPLE_MEDIA_STOPPED;
        writer_done = true;
        __set_PRIMASK(mask);
        return false;
    }
    if (!pending)
        return false;

    // 写者拥有此块直至归还，填充旧 RAM 字节不会占用生产者临界区。
    memcpy(page, "SLG1", 4);
    page[5] = 0;
    size_t end = BLOCK_HEADER + page[4];
    memset(page + end, 0, RUN_STORE_BLOCK_SIZE - end);
    bool ok = tf_archive_append(page);
    uint8_t failure = ok ? 0 : tf_archive_cut_flags();
    uint8_t status = ok ? SAMPLE_MEDIA_WRITING : tf_archive_media_state();
    mask = lock();
    if (ok)
        ++written;
    else
    {
        request_close();
        write_failed = true;
        cut_flags |= failure & RUN_END_FULL ? RUN_END_FULL : RUN_END_IO;
        media_state = (cut_flags & RUN_END_FULL) ? SAMPLE_MEDIA_FULL :
                      status == SAMPLE_MEDIA_READ_ONLY ? SAMPLE_MEDIA_READ_ONLY : SAMPLE_MEDIA_IO;
    }
    __set_PRIMASK(mask);
    return true;
}

/** @brief 写任务只在一轮打开时唤醒，自动排空队列并封存。argument 未用。 */
static void writer_task(void *argument)
{
    (void)argument;
    for (;;)
    {
        osThreadFlagsWait(WAKE, osFlagsWaitAny, osWaitForever);
        for (;;)
        {
            if (drain_one())
                continue;
            uint32_t mask = lock();
            bool done = writer_done;
            __set_PRIMASK(mask);
            if (done)
                break;
            osDelay(1u);
        }
    }
}

bool sample_log_begin(uint32_t id)
{
    // 只在第一次确需记录时建立静态写任务；启动失败时不取得介质所有权。
    static const osThreadAttr_t attr = {
        .name = "sample_log", .priority = osPriorityBelowNormal,
        .stack_mem = writer_stack, .stack_size = sizeof writer_stack,
        .cb_mem = &writer_cb, .cb_size = sizeof writer_cb,
    };
    // 无卡/已满无需写任务；卡可写时按轮号新建，历史封存轮由 TF 独立保留。
    uint8_t probe = tf_archive_media_state();
    open_file = false;
    if (probe == SAMPLE_MEDIA_ABSENT || probe == SAMPLE_MEDIA_FULL)
    {
        media_state = probe;
        return true;
    }
    if (probe != SAMPLE_MEDIA_READY)
    {
        media_state = probe == SAMPLE_MEDIA_UNKNOWN ? SAMPLE_MEDIA_IO : probe;
        return false;
    }
    if (!writer)
        writer = osThreadNew(writer_task, NULL, &attr);
    if (!writer)
    {
        media_state = SAMPLE_MEDIA_IO;
        return false;
    }
    open_file = run_store_begin_samples(id);
    if (!open_file)
    {
        uint8_t failure = tf_archive_media_state();
        media_state = failure == SAMPLE_MEDIA_READY || failure == SAMPLE_MEDIA_WRITING
                      ? SAMPLE_MEDIA_IO : failure;
        return media_state == SAMPLE_MEDIA_ABSENT || media_state == SAMPLE_MEDIA_FULL;
    }
    uint32_t mask = lock();
    sealed = written = used = 0;
    cut_flags = finish_flags = 0;
    stop_requested = write_failed = close_requested = writer_done = false;
    accepting = true;
    media_state = SAMPLE_MEDIA_WRITING;
    __set_PRIMASK(mask);
    osThreadFlagsSet(writer, WAKE);
    return true;
}

void sample_log_stop(void)
{
    uint32_t mask = lock();
    stop_requested = true;
    __set_PRIMASK(mask);
}

bool sample_log_finish(bool partial)
{
    if (!open_file)
        return true;
    uint32_t mask = lock();
    if (!close_requested)
    {
        // STOP 允许最后一份路线快照；在所有样本入口都关闭时记时，端点包含该快照。
        request_close();
        seal();
        finish_flags = (partial ? RUN_END_EARLY : 0u) | (stop_requested ? RUN_END_STOP : 0u);
    }
    __set_PRIMASK(mask);
    osThreadFlagsSet(writer, WAKE);
    // STOP 和自然结束都在撤驱动后等写者交还文件；已因满卡封存的档案保持原样。
    for (;;)
    {
        mask = lock();
        bool done = writer_done;
        __set_PRIMASK(mask);
        if (done)
            break;
        osDelay(1u);
    }
    run_store_tf_closed();
    open_file = false;
    return true;
}
