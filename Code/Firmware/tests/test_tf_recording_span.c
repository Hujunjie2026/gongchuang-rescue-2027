/** @file test_tf_recording_span.c
 * @brief 用内存 FAT32 和实际归档代码回放 11 分钟合成数据，并按同一输入逐块验证恢复值。
 * 固定输入速率来自 T3/T7/T13；不模拟 SD 卡写入延迟、掉电电气特性或无线到达率。
 */
#include "tf_volume_host.h"
#include "tf_archive.h"
#include "archive_clock.h"
#include "sample_log.h"
#include "unity.h"
#include <inttypes.h>
#include <stdio.h>
#include <string.h>

enum { ROUND_MS = 660000u, BLOCK = RUN_STORE_BLOCK_SIZE, ID = 17u };
/** @brief 长流回放验证读取字节；主机时钟保持未校时。 */
archive_clock_snapshot_t archive_clock_snapshot(void) { return (archive_clock_snapshot_t){0}; }
typedef struct {
    uint8_t block[BLOCK];
    unsigned pos;
    uint32_t events, pages;
    bool reading;
} stream_t;

/** @brief 首遍将块写入 TF；第二遍读同一偏移并与重新构造的原始字节逐一对照。 */
static void flush(stream_t *s)
{
    memcpy(s->block, "SLG1", 4);
    s->block[4] = (uint8_t)(s->pos - 6);
    if (s->reading)
    {
        uint8_t readback[BLOCK];
        TEST_ASSERT_TRUE(tf_archive_read(ID, (uint64_t)s->pages * BLOCK, readback, BLOCK));
        TEST_ASSERT_EQUAL_MEMORY(s->block, readback, BLOCK);
    }
    else
    {
        TEST_ASSERT_TRUE(tf_archive_append(s->block));
    }
    ++s->pages;
    memset(s->block, 0, BLOCK);
    s->pos = 6;
}

/** @brief 产生一份带微秒时标的确定性载荷；同一通道在不同采样时刻使用不同字节。 */
static void emit(stream_t *s, sample_type_t kind, uint32_t stamp, unsigned size)
{
    if (s->pos + 6 + size > BLOCK) flush(s);
    uint8_t *event = s->block + s->pos;
    event[0] = (uint8_t)kind;
    event[1] = (uint8_t)size;
    for (unsigned i = 0; i < 4; ++i) event[2 + i] = (uint8_t)(stamp >> (i * 8));
    for (unsigned i = 0; i < size; ++i) event[6 + i] = (uint8_t)(s->events + (unsigned)kind + i);
    s->pos += 6 + size;
    s->events++;
}

/** @brief 以合成时钟送入双编码器1 kHz、HWT 两类各250 Hz、六轴100 Hz、点阵15 Hz等。 */
static void replay(stream_t *s)
{
    s->pos = 6;
    unsigned tof_phase = 0;
    for (uint32_t ms = 0; ms < ROUND_MS; ++ms)
    {
        uint32_t t = ms * 1000u;
        emit(s, SAMPLE_ENCODER, t, 8);
        if (ms % 4 == 0)
        {
            emit(s, SAMPLE_HWT, t, 11);
            emit(s, SAMPLE_HWT, t + 1, 11);
        }
        if (ms % 10 == 0)
        {
            emit(s, SAMPLE_BMI, t, 12);
            emit(s, SAMPLE_DTS_LEFT, t, 23);
            emit(s, SAMPLE_DTS_RIGHT, t, 23);
        }
        if (ms % 20 == 0) emit(s, SAMPLE_DTS_REAR, t, 2);
        if (ms % 50 == 0)
        {
            for (unsigned adc = 0; adc < 8; ++adc) emit(s, SAMPLE_ADC, t + adc, 2);
            emit(s, SAMPLE_BATTERY, t + 8, 8);
            emit(s, SAMPLE_ROUTE, t, 64);
        }
        tof_phase += 15;
        if (tof_phase >= 1000)
        {
            emit(s, SAMPLE_TOF, t, 128);
            tof_phase -= 1000;
        }
    }
    if (s->pos > 6) flush(s);
}

void setUp(void) {}
void tearDown(void) {}

/** @brief 在 32 MiB 合成卷上跨越原十分钟目标和缩小的分段界限，重挂载后校验每个事件。 */
static void test_long_round_and_remount(void)
{
    tf_volume_reset();
    TEST_ASSERT_TRUE(tf_archive_init());
    TEST_ASSERT_TRUE(tf_archive_begin(ID));
    stream_t sent = {0}, received = {.reading = true};
    replay(&sent);
    TEST_ASSERT_TRUE(tf_archive_finish(0));
    TEST_ASSERT_TRUE(tf_archive_init());
    run_store_info_t info = tf_archive_info();
    TEST_ASSERT_EQUAL_UINT32(sent.pages * BLOCK, (uint32_t)info.size);
    TEST_ASSERT_FALSE(info.partial);
    replay(&received);
    TEST_ASSERT_EQUAL_UINT32(sent.events, received.events);
    printf("synthetic_ms=%u events=%" PRIu32 " blocks=%" PRIu32 " bytes=%" PRIu32 "\n",
           ROUND_MS, sent.events, sent.pages, (uint32_t)info.size);
}
int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_long_round_and_remount);
    return UNITY_END();
}
