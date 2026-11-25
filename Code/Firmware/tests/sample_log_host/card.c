/** @file card.c @brief 主机记录器测试的可拔介质事务替身；真实 FAT32 单独在 TF 归档测试覆盖。 */
#include "tf_archive.h"
#include "sample_log.h"
#include <string.h>

static uint8_t bytes[(SAMPLE_LOG_QUEUE_BLOCKS + 1u) * RUN_STORE_BLOCK_SIZE];
static run_store_info_t saved;
static uint8_t media;
static uint32_t limit;
static uint64_t erased_size;
static uint32_t erased_crc;
static bool present, readonly, broken;

/** @brief 每例从无卡开始，旧 NOR 独立初始化。 */
void sample_host_reset_card(void)
{
    saved = (run_store_info_t){0};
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
    present = true;
}

bool tf_archive_init(void)
{
    media = !present ? SAMPLE_MEDIA_ABSENT : readonly ? SAMPLE_MEDIA_READ_ONLY :
            saved.state == RUN_STORE_READY ? SAMPLE_MEDIA_PENDING : SAMPLE_MEDIA_READY;
    return present;
}
uint8_t tf_archive_media_state(void) { return media; }
run_store_info_t tf_archive_info(void)
{
    return present ? saved : (run_store_info_t){.state=RUN_STORE_FAULT};
}
bool tf_archive_begin(uint32_t id)
{
    if (!present || readonly || saved.state != RUN_STORE_EMPTY || id <= saved.id)
        return false;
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
bool tf_archive_read(uint32_t id, uint64_t offset, uint8_t *out, uint8_t n)
{
    if (id != saved.id || offset > saved.size || n > saved.size-offset)
        return false;
    if (saved.size > sizeof bytes)
    {
        // 4 GiB 高位地址读出独立标记，截断地址会得到不同数据。
        memset(out, (int)(offset >> 32), n);
        return true;
    }
    memcpy(out, bytes+offset, n);
    return true;
}
bool tf_archive_delete(uint32_t id, uint64_t size, uint32_t crc)
{
    if (saved.state != RUN_STORE_READY || id!=saved.id || size!=saved.size || crc!=saved.crc)
        return false;
    erased_size = size;
    erased_crc = crc;
    saved = (run_store_info_t){.state=RUN_STORE_EMPTY,.id=id};
    return true;
}
/** @brief 仅检查模拟卡的最后删除回执，不接受任何 READY 轮。 */
bool tf_archive_was_deleted(uint32_t id, uint64_t size, uint32_t crc)
{
    return present && saved.state == RUN_STORE_EMPTY && id && saved.id == id &&
           size == erased_size && crc == erased_crc;
}
