/** @file card.c @brief 主机记录器测试的可拔介质事务替身；真实 FAT32 单独在 TF 归档测试覆盖。 */
#include "tf_archive.h"
#include "sample_log.h"
#include <string.h>

static uint8_t bytes[(SAMPLE_LOG_QUEUE_BLOCKS + 1u) * RUN_STORE_BLOCK_SIZE];
static run_store_info_t saved, previous;
static uint8_t previous_bytes[sizeof bytes];
static uint32_t high_id, erased_id;
static uint8_t media;
static uint32_t limit;
static uint64_t erased_size, captured_end_us;
/** @brief 返回 writer 交给 TF 的端点，供封轮边界测试与模拟排空延迟独立比较。 */
uint64_t sample_host_end_us(void) { return captured_end_us; }
static uint32_t erased_crc;
static bool present, readonly, broken;

/** @brief 每例从无卡开始，旧 NOR 独立初始化。 */
void sample_host_reset_card(void)
{
    previous = saved = (run_store_info_t){0};
    high_id = erased_id = 0;
    media = SAMPLE_MEDIA_ABSENT;
    present = readonly = broken = false;
    limit = sizeof bytes;
}
/** @brief 注入卡的存在/写保护/容量（逻辑块数）。 */
void sample_host_card(bool inserted, bool locked, unsigned blocks)
{
    present = inserted;
    readonly = locked;
    limit = blocks * RUN_STORE_BLOCK_SIZE;
}
/** @brief 下一块返回真实 I/O 故障。 */
void sample_host_tf_fault(void) { broken = true; }
/** @brief 给只读分派设置一个超过 4 GiB 的合成档案边界。 */
void sample_host_large_archive(void)
{
    saved = (run_store_info_t){.state=RUN_STORE_READY,.id=99,.size=UINT64_C(0x100000028),.crc=123};
    high_id = saved.id;
    present = true;
}

bool tf_archive_init(void)
{
    media = !present ? SAMPLE_MEDIA_ABSENT : readonly ? SAMPLE_MEDIA_READ_ONLY : SAMPLE_MEDIA_READY;
    return present;
}
uint8_t tf_archive_media_state(void) { return media; }
run_store_info_t tf_archive_info(void)
{
    if (!present)
        return (run_store_info_t){.state=RUN_STORE_FAULT};
    return saved.state == RUN_STORE_EMPTY && previous.state == RUN_STORE_READY ? previous : saved;
}
bool tf_archive_begin(uint32_t id)
{
    if (!present || readonly || id <= high_id || saved.state == RUN_STORE_WRITING)
        return false;
    if (saved.state == RUN_STORE_READY)
    {
        if (previous.state == RUN_STORE_READY)
            return false; /* 替身只需要两个独立轮，真实 FAT32 的轮数由目录决定。 */
        previous = saved;
        memcpy(previous_bytes, bytes, sizeof bytes);
    }
    high_id = id;
    saved = (run_store_info_t){.state=RUN_STORE_WRITING,.id=id};
    media = SAMPLE_MEDIA_WRITING;
    return true;
}
bool tf_archive_append(const uint8_t block[248])
{
    if (!present || broken || saved.size+248 > limit || saved.size+248 > sizeof bytes)
    {
        saved.flags |= broken || !present ? RUN_END_IO : RUN_END_FULL;
        media = saved.flags & RUN_END_IO ? SAMPLE_MEDIA_IO : SAMPLE_MEDIA_FULL;
        return false;
    }
    memcpy(bytes+saved.size, block, 248);
    saved.size += 248;
    return true;
}
uint8_t tf_archive_cut_flags(void) { return saved.flags; }
bool tf_archive_mark_cut(uint8_t flags) { saved.flags |= flags; return true; }
bool tf_archive_finish(uint8_t flags)
{
    saved.flags |= flags;
    saved.partial = saved.flags != 0;
    saved.state = RUN_STORE_READY;
    media = SAMPLE_MEDIA_STOPPED;
    return true;
}
bool tf_archive_finish_at(uint8_t flags, uint64_t end_mono_us)
{
    captured_end_us = end_mono_us;
    return tf_archive_finish(flags);
}
bool tf_archive_read(uint32_t id, uint64_t offset, uint8_t *out, uint8_t n)
{
    tf_archive_desc_t desc;
    if (!tf_archive_describe(id, &desc) || offset > desc.info.size || n > desc.info.size-offset)
        return false;
    if (desc.info.size > sizeof bytes)
        memset(out, (int)(offset >> 32), n); // 稀疏的高位逻辑地址测试图样。
    else
        memcpy(out, (id == saved.id ? bytes : previous_bytes) + offset, n);
    return true;
}
uint32_t tf_archive_watermark(void) { return high_id; }

bool tf_archive_describe(uint32_t id, tf_archive_desc_t *out)
{
    run_store_info_t row = id == saved.id && saved.state == RUN_STORE_READY ? saved : previous;
    if (!present || row.state != RUN_STORE_READY || row.id != id)
        return false;
    *out = (tf_archive_desc_t){.info=row, .time_flags=5, .start_us=700,
                               .start_utc_us=UINT64_C(0x123456789abcdef0)};
    out->info.medium = RUN_MEDIA_TF;
    return true;
}

int tf_archive_next(uint32_t cursor, uint32_t *next, tf_archive_desc_t *out)
{
    if (!cursor && previous.state == RUN_STORE_READY)
    {
        *next = 1;
        return tf_archive_describe(previous.id, out) ? 1 : -1;
    }
    if (cursor <= 1 && saved.state == RUN_STORE_READY)
    {
        *next = 2;
        return tf_archive_describe(saved.id, out) ? 1 : -1;
    }
    return cursor <= 2 ? 0 : -1;
}

bool tf_archive_delete(uint32_t id, uint64_t size, uint32_t crc)
{
    tf_archive_desc_t desc;
    if (!tf_archive_describe(id, &desc) || size != desc.info.size || crc != desc.info.crc)
        return false;
    erased_id = id;
    erased_size = size;
    erased_crc = crc;
    if (saved.id == id)
        saved = (run_store_info_t){.state=RUN_STORE_EMPTY,.id=high_id};
    else
        previous = (run_store_info_t){0};
    return true;
}
/** @brief 仅检查模拟卡的最后删除回执，不接受任何 READY 轮。 */
bool tf_archive_was_deleted(uint32_t id, uint64_t size, uint32_t crc)
{
    return present && id && erased_id == id &&
           size == erased_size && crc == erased_crc;
}
