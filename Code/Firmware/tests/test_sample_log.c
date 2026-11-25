/** @file test_sample_log.c
 * @brief 真实记录器+真实存储层的离线测试。NOR 模型和掉电注入见 test_run_store.c。
 * 调度替身可令独立写任务停顿任意久；每次推进时执行生产版 writer_task，直至其主动等待。
 */
#include "unity.h"
#include "sample_log.h"
#include "run_store.h"
#include "cmsis_os2.h"
#include <setjmp.h>
#include <string.h>

extern bool host_seed_old_firmware;
void sample_host_card(bool inserted, bool locked, unsigned blocks);
void sample_host_tf_fault(void);
void sample_host_large_archive(void);
unsigned sample_host_nor_mutations(void);
uint32_t motor_test_primask; /* 复用 motor_hal 的 Cortex-M 中断屏蔽寄存器替身。 */
static osThreadFunc_t worker;
static jmp_buf yield;
static bool dispatching, first_wait, reject_thread;
static uint64_t clock_us, flush_delay_us;
uint64_t sample_host_end_us(void);

/** @brief 主机 TIM2 的可控微秒计数。 */
uint32_t time_us(void) { return (uint32_t)clock_us; }
uint64_t time_us64(void) { return clock_us; }
/** @brief 注册真实任务入口，测试显式控制何时让出 CPU。 */
osThreadId_t osThreadNew(osThreadFunc_t f, void *arg, const osThreadAttr_t *attr)
{
    (void)arg;
    (void)attr;
    if (reject_thread) return NULL;
    worker = f;
    return &clock_us;
}
/** @brief 恢复任务到下一个等候点，以同步方式模拟写者追上队列。 */
static void pump(void)
{
    dispatching = first_wait = true;
    if (!setjmp(yield))
        worker(NULL);
    dispatching = false;
}
/** @brief 首次等待允许调度，下一次等待表示写者已经回到空闲。 */
uint32_t osThreadFlagsWait(uint32_t flags, uint32_t options, uint32_t timeout)
{
    (void)options;
    (void)timeout;
    if (!first_wait)
        longjmp(yield, 1);
    first_wait = false;
    return flags;
}
/** @brief 捕获唤醒请求；由测试或停止等待点显式推进写任务。 */
uint32_t osThreadFlagsSet(osThreadId_t id, uint32_t flags)
{
    (void)id;
    return flags;
}
/** @brief 写任务的等待结束本次调度；停车任务的等待会运行一次写任务。 */
osStatus_t osDelay(uint32_t ticks)
{
    (void)ticks;
    if (dispatching)
        longjmp(yield, 1);
    clock_us += flush_delay_us; // 样本入口已关闭，模拟 TF 卡迟迟才完成最后一次排空。
    flush_delay_us = 0;
    pump();
    return osOK;
}

/** @brief 以空白 NOR 和一张可写卡启动，关闭历史 NOR 写入夹具。 */
static void start_round(void)
{
    host_seed_old_firmware = false;
    sample_host_card(true, false, SAMPLE_LOG_QUEUE_BLOCKS + 1u);
    TEST_ASSERT_TRUE(run_store_init());
    TEST_ASSERT_TRUE(sample_log_begin(42));
}

/** @brief 只在已插可写卡时需要写任务；资源不足拒绝，恢复后可复用同一张空卡。 */
static void test_missing_writer_gates_recording(void)
{
    host_seed_old_firmware = false;
    sample_host_card(true, false, 2);
    TEST_ASSERT_TRUE(run_store_init());
    reject_thread = true;
    TEST_ASSERT_FALSE(sample_log_begin(42));
    TEST_ASSERT_EQUAL_UINT8(SAMPLE_MEDIA_IO, sample_log_media_state());
    TEST_ASSERT_EQUAL_INT(RUN_STORE_EMPTY, run_store_info().state);
    reject_thread = false;
    TEST_ASSERT_TRUE(run_store_refresh());
    TEST_ASSERT_TRUE(sample_log_begin(42));
    TEST_ASSERT_TRUE(sample_log_finish(false));
    TEST_ASSERT_EQUAL_UINT(0, sample_host_nor_mutations());
}

/** @brief 回绕前后两个独立 HWT 帧、重复 ToF、所有类型和停车后的最终路线快照。 */
static void test_events_stop_and_reboot(void)
{
    start_round();
    const uint8_t kinds[] = {1,1,2,3,3,4,5,6,7,8,9};
    const uint8_t widths[] = {11,11,12,128,128,23,23,2,8,8,64};
    uint8_t original[11][128] = {{0}};
    for (unsigned i = 0; i < sizeof kinds; ++i)
    {
        memset(original[i], i == 4 ? 3 : (int)i, widths[i]);
        if (i < 2)
        {
            original[i][0] = 0x55;
            original[i][1] = 0x52u + i;
        }
        clock_us = UINT32_MAX - 5u + i;
        if (kinds[i] == SAMPLE_ROUTE)
        {
            sample_log_stop();
            TEST_ASSERT_FALSE(sample_log_capture(SAMPLE_HWT, clock_us, original[0], 11));
            TEST_ASSERT_TRUE(sample_log_route(original[i]));
        }
        else
            TEST_ASSERT_TRUE(sample_log_capture((sample_type_t)kinds[i], clock_us, original[i], widths[i]));
    }
    TEST_ASSERT_TRUE(sample_log_finish(true));
    TEST_ASSERT_TRUE(run_store_init());
    run_store_info_t info = run_store_info();
    TEST_ASSERT_EQUAL_UINT8(RUN_END_EARLY | RUN_END_STOP, info.flags);
    unsigned event = 0;
    for (uint32_t offset = 0; offset < info.size; offset += 248)
    {
        uint8_t page[248];
        TEST_ASSERT_TRUE(run_store_read(42, offset, page, sizeof page));
        TEST_ASSERT_EQUAL_MEMORY("SLG1", page, 4);
        unsigned end = 6u + page[4] + 256u * page[5], pos = 6;
        TEST_ASSERT_LESS_OR_EQUAL_UINT(sizeof page, end);
        while (pos < end)
        {
            TEST_ASSERT_LESS_THAN_UINT(sizeof kinds, event);
            TEST_ASSERT_EQUAL_UINT8(kinds[event], page[pos]);
            TEST_ASSERT_EQUAL_UINT8(widths[event], page[pos+1]);
            uint32_t timestamp;
            memcpy(&timestamp, page + pos + 2, 4);
            TEST_ASSERT_EQUAL_UINT32(UINT32_MAX - 5u + event, timestamp);
            pos += 6;
            TEST_ASSERT_LESS_OR_EQUAL_UINT(end, pos + widths[event]);
            TEST_ASSERT_EQUAL_MEMORY(original[event], page + pos, widths[event]);
            pos += widths[event++];
        }
        if (end < sizeof page)
            TEST_ASSERT_EACH_EQUAL_UINT8(0, page + end, sizeof page - end);
    }
    TEST_ASSERT_EQUAL_UINT(sizeof kinds, event);
}

/** @brief 写者长时间失调度：无阻塞拒收、路线继续、掉电恢复时显式标明背压。 */
static void test_backpressure_after_restart(void)
{
    uint8_t frame[128] = {0};
    start_round();
    for (unsigned i = 0; i < SAMPLE_LOG_QUEUE_BLOCKS; ++i)
        TEST_ASSERT_TRUE(sample_log_capture(SAMPLE_TOF, i, frame, 128));
    clock_us = UINT64_C(0x100000010);
    TEST_ASSERT_FALSE(sample_log_capture(SAMPLE_TOF, SAMPLE_LOG_QUEUE_BLOCKS, frame, 128));
    clock_us += UINT64_C(0x100000000); // 背压时刻也须先锁存，不能在排空时按低 32 位猜回绕。
    TEST_ASSERT_TRUE(sample_log_route(frame));
    pump();
    TEST_ASSERT_TRUE(sample_log_finish(false));
    TEST_ASSERT_TRUE(run_store_init());
    run_store_info_t info = run_store_info();
    TEST_ASSERT_EQUAL_UINT32(SAMPLE_LOG_QUEUE_BLOCKS * 248u, info.size);
    TEST_ASSERT_EQUAL_UINT8(RUN_END_BACKPRESSURE, info.flags);
    TEST_ASSERT_EQUAL_UINT64(UINT64_C(0x100000010), sample_host_end_us());
    TEST_ASSERT_TRUE(info.partial);
}

/** @brief TF 返回满卡后自动封存完整前缀；路线继续，STOP 不重复关闭。 */
static void test_full_media_continues_route(void)
{
    uint8_t frame[128] = {0};
    start_round();
    sample_host_card(true, false, 2);
    for (unsigned i = 0; i < 4; ++i)
    {
        TEST_ASSERT_TRUE(sample_log_capture(SAMPLE_TOF, i, frame, 128));
        pump();
    }
    TEST_ASSERT_EQUAL_UINT8(SAMPLE_MEDIA_FULL, sample_log_media_state());
    TEST_ASSERT_TRUE(sample_log_route(frame));
    TEST_ASSERT_TRUE(sample_log_finish(false));
    run_store_info_t info = run_store_info();
    TEST_ASSERT_EQUAL_UINT8(RUN_END_FULL, info.flags);
    TEST_ASSERT_EQUAL_UINT32(496, info.size);
    TEST_ASSERT_EQUAL_UINT(0, sample_host_nor_mutations());
}

/** @brief 写错与正常闭轮、满卡单独上报，旧 NOR 从未作为备用写入目标。 */
static void test_io_error_recovers_durable_prefix(void)
{
    uint8_t frame[128] = {0};
    start_round();
    TEST_ASSERT_TRUE(sample_log_capture(SAMPLE_TOF, 1, frame, 128));
    TEST_ASSERT_TRUE(sample_log_capture(SAMPLE_TOF, 2, frame, 128));
    pump();
    TEST_ASSERT_TRUE(sample_log_capture(SAMPLE_TOF, 3, frame, 128));
    sample_host_tf_fault();
    pump();
    TEST_ASSERT_EQUAL_UINT8(SAMPLE_MEDIA_IO, sample_log_media_state());
    TEST_ASSERT_TRUE(sample_log_route(frame));
    TEST_ASSERT_TRUE(sample_log_finish(true));
    run_store_info_t info = run_store_info();
    TEST_ASSERT_EQUAL_UINT8(RUN_END_IO, info.flags);
    TEST_ASSERT_EQUAL_UINT32(248, info.size);
}

/** @brief 无卡启动和中途插卡均不能写 NOR 或开半轮；下轮重探，禁写单独可见。 */
static void test_card_choice_latched(void)
{
    uint8_t frame[64] = {0};
    host_seed_old_firmware = false;
    TEST_ASSERT_TRUE(run_store_init());
    TEST_ASSERT_TRUE(sample_log_begin(1));
    TEST_ASSERT_EQUAL_UINT8(SAMPLE_MEDIA_ABSENT, sample_log_media_state());
    sample_host_card(true, false, 2);
    TEST_ASSERT_TRUE(sample_log_route(frame));
    TEST_ASSERT_TRUE(sample_log_finish(false));
    TEST_ASSERT_EQUAL_UINT32(0, run_store_info().id);
    sample_host_card(true, true, 2);
    TEST_ASSERT_TRUE(run_store_refresh());
    TEST_ASSERT_FALSE(sample_log_begin(2));
    TEST_ASSERT_EQUAL_UINT8(SAMPLE_MEDIA_READ_ONLY, sample_log_media_state());
    TEST_ASSERT_TRUE(sample_log_finish(false));
    sample_host_card(true, false, 2);
    TEST_ASSERT_TRUE(run_store_refresh());
    TEST_ASSERT_TRUE(sample_log_begin(3));
    TEST_ASSERT_TRUE(sample_log_route(frame));
    TEST_ASSERT_TRUE(sample_log_finish(false));
    TEST_ASSERT_EQUAL_UINT8(SAMPLE_MEDIA_STOPPED, sample_log_media_state());
    TEST_ASSERT_EQUAL_UINT32(248, run_store_info().size);
    TEST_ASSERT_EQUAL_UINT(0, sample_host_nor_mutations());
}

/** @brief 旧档优先，两介质确认互不串用，超过 4 GiB 的长度、偏移保留高位。 */
static void test_dual_archive_and_large_offsets(void)
{
    uint8_t old[64] = {0}, out=0;
    TEST_ASSERT_TRUE(run_store_init());
    TEST_ASSERT_TRUE(run_store_begin(1));
    TEST_ASSERT_TRUE(run_store_append(old, sizeof old));
    TEST_ASSERT_TRUE(run_store_finish(false));
    run_store_info_t legacy=run_store_info();
    sample_host_large_archive();
    TEST_ASSERT_TRUE(run_store_init());
    TEST_ASSERT_EQUAL_UINT8(RUN_MEDIA_NOR, run_store_info().medium);
    TEST_ASSERT_FALSE(run_store_delete_from(RUN_MEDIA_TF,1,legacy.size,legacy.crc));
    TEST_ASSERT_TRUE(run_store_delete_from(RUN_MEDIA_NOR,1,legacy.size,legacy.crc));
    TEST_ASSERT_EQUAL_UINT8(RUN_MEDIA_TF, run_store_info().medium);
    TEST_ASSERT_TRUE(run_store_read(99,UINT64_C(0x100000000),&out,1));
    TEST_ASSERT_EQUAL_UINT8(1,out);
    TEST_ASSERT_FALSE(run_store_delete_from(RUN_MEDIA_TF,99,40,123));
    TEST_ASSERT_TRUE(run_store_delete_from(RUN_MEDIA_TF,99,UINT64_C(0x100000028),123));
}

/** @brief 连续两轮均经过真实 writer；首轮保持独立可导出，删除新轮后不能复用其轮号。 */
static void test_two_rounds_retain_samples(void)
{
    uint8_t sample[64] = {0x41}, a[248], b[248];
    start_round();
    TEST_ASSERT_TRUE(sample_log_route(sample));
    TEST_ASSERT_TRUE(sample_log_finish(false));
    TEST_ASSERT_TRUE(run_store_refresh());
    TEST_ASSERT_EQUAL_UINT8(SAMPLE_MEDIA_READY, sample_log_media_state());
    TEST_ASSERT_TRUE(sample_log_begin(43));
    TEST_ASSERT_EQUAL_INT(RUN_STORE_READY, run_store_info().state);
    TEST_ASSERT_EQUAL_UINT32(42, run_store_info().id); // 运行中遥测仍报告此前可提取的轮号。
    sample[0] = 0x42;
    TEST_ASSERT_TRUE(sample_log_route(sample));
    sample_log_stop();
    TEST_ASSERT_TRUE(sample_log_finish(true));
    TEST_ASSERT_TRUE(run_store_init());
    TEST_ASSERT_TRUE(run_store_read_from(RUN_MEDIA_TF, 42, 0, a, sizeof a));
    TEST_ASSERT_TRUE(run_store_read_from(RUN_MEDIA_TF, 43, 0, b, sizeof b));
    TEST_ASSERT_EQUAL_UINT8(0x41, a[12]);
    TEST_ASSERT_EQUAL_UINT8(0x42, b[12]);
    run_store_desc_t later;
    TEST_ASSERT_EQUAL_INT(1, run_store_describe(RUN_MEDIA_TF, 43, &later));
    TEST_ASSERT_EQUAL_UINT8(RUN_END_STOP | RUN_END_EARLY, later.info.flags);
    TEST_ASSERT_TRUE(run_store_delete_from(RUN_MEDIA_TF, 43, later.info.size, later.info.crc));
    TEST_ASSERT_TRUE(run_store_refresh());
    TEST_ASSERT_FALSE(run_store_begin_samples(43));
    TEST_ASSERT_EQUAL_UINT32(42, run_store_info().id);
    TEST_ASSERT_TRUE(run_store_read_from(RUN_MEDIA_TF, 42, 0, b, sizeof b));
    TEST_ASSERT_EQUAL_MEMORY(a, b, sizeof a);
}

/** @brief 自然结束与 STOP 的最后控制快照均早于异步刷卡，跨 TIM2 回绕不延长采集。 */
static void test_end_at_capture_gate(void)
{
    uint8_t frame[64] = {0};
    clock_us = UINT32_MAX - UINT64_C(20);
    start_round();
    for (unsigned stop = 0; stop <= 1; ++stop)
    {
        if (stop)
        {
            TEST_ASSERT_TRUE(run_store_refresh());
            TEST_ASSERT_TRUE(sample_log_begin(43));
            sample_log_stop();
        }
        TEST_ASSERT_TRUE(sample_log_route(frame));
        uint64_t gate = clock_us;
        flush_delay_us = UINT64_C(2000000);
        TEST_ASSERT_TRUE(sample_log_finish(stop != 0));
        TEST_ASSERT_EQUAL_UINT64(gate + 2000000u, clock_us);
        TEST_ASSERT_EQUAL_UINT64(gate, sample_host_end_us());
    }
}

/** @brief 注册有界记录器的端到端测试。 */
void run_sample_log_tests(void)
{
    RUN_TEST(test_missing_writer_gates_recording);
    RUN_TEST(test_events_stop_and_reboot);
    RUN_TEST(test_backpressure_after_restart);
    RUN_TEST(test_full_media_continues_route);
    RUN_TEST(test_io_error_recovers_durable_prefix);
    RUN_TEST(test_card_choice_latched);
    RUN_TEST(test_dual_archive_and_large_offsets);
    RUN_TEST(test_two_rounds_retain_samples);
    RUN_TEST(test_end_at_capture_gate);
}
