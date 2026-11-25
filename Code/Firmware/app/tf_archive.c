/** @file tf_archive.c
 * @brief T7 FAT32 档案：0:/GCARCH1/STATE.BIN 两个独立的 512 B 校验槽，目录/轮号/分段均为 8.3。
 * 分段头标记所有者，其后每帧为 248 B 原文、段内序号和 CRC32。逻辑导出只包含原文。
 * OPEN 在写数据前持久化，READY 在数据同步后提交，DELETE 在删除首段前提交。
 * R0.12c f_write 可能成功但短写（满盘）；f_sync 推进可恢复前缀。见 FatFs doc/write、doc/sync。
 * 所有 FIL/FATFS 均只由 run_store 的当前所有者访问，不在采集中重挂载。
 */
#include "tf_archive.h"
#include "archive_clock.h"
#include "sample_log.h"
#include "ff.h"
#include "diskio.h"
#include <inttypes.h>
#include <stdio.h>
#include <string.h>

#define ROOT "0:/GCARCH1"
#define CATALOG ROOT "/STATE.BIN"
/* 生产段约 64 MiB，FAT32 最大卷也不会耗尽单目录的短文件名条目。主机可缩小段界做回归。 */
#ifndef TF_SEGMENT_FRAMES
#define TF_SEGMENT_FRAMES 262144u
#endif
enum { SECTOR = 512, FRAME = 256, BLOCK = RUN_STORE_BLOCK_SIZE, SYNC_FRAMES = 64,
       CHECKPOINT_FRAMES = 4096, PH_EMPTY = 1, PH_OPEN, PH_READY, PH_DELETE };
_Static_assert(BLOCK + 8 == FRAME && TF_SEGMENT_FRAMES <= (UINT32_MAX - SECTOR) / FRAME,
               "segment must fit a FAT32 file");
typedef struct {
    uint32_t seq, phase, id, parts, crc, flags;
    uint64_t size;
    uint64_t start_us, end_us, start_utc_us, end_utc_us;
    uint32_t time_flags, high_id, deleted_id, deleted_crc;
    uint64_t deleted_size;
} catalog_t;
static FATFS fs;
static FIL state_file, segment;
static catalog_t meta;
static run_store_info_t info;
static uint8_t media, sector[SECTOR], frame[FRAME];
static bool have_catalog, writable, opened, writing, cached;
static uint32_t segment_no, segment_owner, cached_frame;
static run_store_info_t read_snapshot;
static DIR listing;
static uint32_t list_cursor;

/** @brief CRC-32/ISO-HDLC，与 PC zlib 一致；prev 为前缀 CRC，n 为字节数。 */
static uint32_t crc_update(uint32_t prev, const uint8_t *b, size_t n)
{
    uint32_t crc = ~prev;
    while (n--)
    {
        crc ^= *b++;
        for (unsigned bit = 0; bit < 8u; ++bit)
            crc = (crc >> 1) ^ ((0u - (crc & 1u)) & 0xedb88320u);
    }
    return ~crc;
}

/** @brief 写一个小端 uint32；不依赖 ABI 对齐。 */
static void put32(uint8_t *p, uint32_t v)
{
    for (unsigned i = 0; i < 4; ++i)
        p[i] = (uint8_t)(v >> (8u * i));
}

/** @brief 从介质数据读取小端 uint32。 */
static uint32_t get32(const uint8_t *p)
{
    return p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

/** @brief 跨 Cortex-M 和 PC 保存同样的 uint64 小端时间或字节计数。 */
static void put64(uint8_t *p, uint64_t v)
{
    put32(p, (uint32_t)v);
    put32(p+4, (uint32_t)(v >> 32));
}

/** @brief 从非对齐的文件字段解出无符号 64 位数。 */
static uint64_t get64(const uint8_t *p)
{
    return get32(p) | ((uint64_t)get32(p+4) << 32);
}

/** @brief 将 FatFs 错误映射为可观测介质状态。 */
static bool fail(FRESULT fr)
{
    DSTATUS status = disk_status(0);
    if (fr == FR_NOT_READY && (status & STA_NODISK))
        media = SAMPLE_MEDIA_ABSENT;
    else if (fr == FR_WRITE_PROTECTED || (status & STA_PROTECT))
        media = SAMPLE_MEDIA_READ_ONLY;
    else
        media = SAMPLE_MEDIA_IO;
    // DENIED 也可能是权限或坏链，只有空闲簇数确实为零才报告满盘。
    if (fr == FR_DENIED && media == SAMPLE_MEDIA_IO)
    {
        DWORD free_clusters;
        FATFS *volume;
        if (f_getfree("0:", &free_clusters, &volume) == FR_OK && free_clusters == 0)
            media = SAMPLE_MEDIA_FULL;
    }
    return false;
}

/** @brief 写满指定长度，FatFs 成功的短写独立报告卡满。 */
static bool write_all(FIL *fp, const void *buf, UINT n)
{
    UINT written = 0;
    FRESULT fr = f_write(fp, buf, n, &written);
    if (fr != FR_OK)
        return fail(fr);
    if (written == n)
        return true;
    media = SAMPLE_MEDIA_FULL;
    return false;
}

/** @brief 文件读取必须得到指定的 n 字节；短读说明文件不符合已声明的布局。 */
static bool read_all(FIL *fp, void *buf, UINT n)
{
    UINT actual = 0;
    FRESULT fr = f_read(fp, buf, n, &actual);
    return (fr == FR_OK && actual == n) || fail(fr);
}

/** @brief 关闭当前分段并使读缓存失效；写者关闭也检查同步结果。 */
static bool close_segment(void)
{
    FRESULT fr = opened ? f_close(&segment) : FR_OK;
    opened = writing = cached = false;
    return fr == FR_OK || fail(fr);
}

/** @brief 持久目录槽解码，先校验魔数与 CRC，再接受长度和段数。 */
static bool decode(catalog_t *m, bool manifest)
{
    bool legacy = !manifest && !memcmp(sector, "GCARCH01", 8);
    if ((!legacy && memcmp(sector, manifest ? "GCRUN002" : "GCARCH02", 8)) ||
        get32(sector+40) != crc_update(0, sector, 40) ||
        (!legacy && get32(sector+100) != crc_update(0, sector, 100)))
        return false;
    *m = (catalog_t){.seq=get32(sector+8), .phase=get32(sector+12), .id=get32(sector+16),
        .parts=get32(sector+20), .crc=get32(sector+24), .flags=get32(sector+28),
        .size=get32(sector+32) | ((uint64_t)get32(sector+36) << 32)};
    m->high_id = legacy ? m->id : get32(sector+44);
    if (!legacy)
    {
        m->deleted_id = get32(sector+48);
        m->deleted_crc = get32(sector+52);
        m->deleted_size = get64(sector+56);
        m->time_flags = get32(sector+64);
        m->start_us = get64(sector+68);
        m->end_us = get64(sector+76);
        m->start_utc_us = get64(sector+84);
        m->end_utc_us = get64(sector+92);
    }
    else if (m->phase == PH_EMPTY)
    {
        m->deleted_id = m->id;
        m->deleted_crc = m->crc;
        m->deleted_size = m->size;
    }
    return m->high_id >= m->id && m->time_flags <= 15u &&
           m->phase >= PH_EMPTY && m->phase <= PH_DELETE && m->flags <= UINT8_MAX &&
           (m->phase == PH_EMPTY || m->id) && m->size % BLOCK == 0 &&
           (m->phase == PH_EMPTY || m->size / BLOCK <= (uint64_t)m->parts * TF_SEGMENT_FRAMES);
}

/** @brief 按小端固定宽度编码一个完整目录扇区，返回用于回读对照的正文 CRC。 */
static uint32_t encode(catalog_t next, bool manifest)
{
    memset(sector, 0, sizeof sector);
    memcpy(sector, manifest ? "GCRUN002" : "GCARCH02", 8);
    put32(sector+8, next.seq); put32(sector+12, next.phase); put32(sector+16, next.id);
    put32(sector+20, next.parts); put32(sector+24, next.crc); put32(sector+28, next.flags);
    put32(sector+32, (uint32_t)next.size); put32(sector+36, (uint32_t)(next.size >> 32));
    put32(sector+40, crc_update(0, sector, 40));
    put32(sector+44, next.high_id); put32(sector+48, next.deleted_id); put32(sector+52, next.deleted_crc);
    put64(sector+56, next.deleted_size);
    put32(sector+64, next.time_flags);
    put64(sector+68, next.start_us); put64(sector+76, next.end_us);
    put64(sector+84, next.start_utc_us); put64(sector+92, next.end_utc_us);
    const uint32_t checksum = crc_update(0, sector, 100);
    put32(sector+100, checksum);
    return checksum;
}

/** @brief 交替覆盖预分配槽，写穿并独立读回后才发布新状态；失败不得继续改介质。 */
static bool write_slot(const char *path, catalog_t next, bool manifest)
{
    const uint32_t checksum = encode(next, manifest);
    FSIZE_t pos = (next.seq & 1u) * SECTOR;
    FRESULT fr = f_open(&state_file, path, FA_READ | FA_WRITE);
    if (fr != FR_OK)
        return fail(fr);
    fr = f_lseek(&state_file, pos);
    bool ok = fr == FR_OK && write_all(&state_file, sector, SECTOR);
    FRESULT closed = f_close(&state_file);
    if (closed != FR_OK || fr != FR_OK)
        return fail(closed != FR_OK ? closed : fr);
    if (!ok)
        return false;
    fr = f_open(&state_file, path, FA_READ);
    if (fr != FR_OK)
        return fail(fr);
    catalog_t back;
    ok = f_lseek(&state_file, pos) == FR_OK && read_all(&state_file, sector, SECTOR) &&
         decode(&back, manifest) && get32(sector+100) == checksum;
    if (f_close(&state_file) != FR_OK || !ok)
        return fail(FR_DISK_ERR);
    return true;
}

/** @brief 更新根事务，跨开轮和选择性删除保留已用轮号及最近一次显式删除回执。 */
static bool save(catalog_t next)
{
    next.seq = meta.seq + 1u;
    next.high_id = meta.high_id > next.id ? meta.high_id : next.id;
    next.deleted_id = meta.deleted_id;
    next.deleted_size = meta.deleted_size;
    next.deleted_crc = meta.deleted_crc;
    if (next.phase == PH_EMPTY)
    {
        next.deleted_id = next.id;
        next.deleted_size = next.size;
        next.deleted_crc = next.crc;
    }
    if (!write_slot(CATALOG, next, false))
        return false;
    meta = next;
    return true;
}

/** @brief 路径仅从受校验轮号和段序号生成；NULL 索引生成本轮目录。 */
static void path_for(char path[48], uint32_t id, const uint32_t *part)
{
    if (part)
        snprintf(path, 48, ROOT "/%08" PRIX32 "/%08" PRIX32 ".SEG", id, *part);
    else
        snprintf(path, 48, ROOT "/%08" PRIX32, id);
}

/* 独立清单结果：读错不能跳过，只有已识别的坏清单可带游标继续；外来文件不属于档案。 */
enum { SLOT_CORRUPT = -3, SLOT_FOREIGN = -2, SLOT_IO = -1, SLOT_MISSING = 0, SLOT_FOUND = 1 };

/** @brief 读取两个 512 B 槽，返回最新有效记录或 SLOT_* 原因。只读，调用者串行持卡。 */
static int read_slots(const char *path, bool manifest, catalog_t *out)
{
    FRESULT fr = f_open(&state_file, path, FA_READ);
    if (fr == FR_NO_FILE || fr == FR_NO_PATH)
        return SLOT_MISSING;
    if (fr != FR_OK)
        return SLOT_IO;
    FSIZE_t size = f_size(&state_file);
    bool ok = true, found = false, recognized = false;
    for (unsigned i = 0; i < 2 && size > i * SECTOR; ++i)
    {
        // 短清单也检查现存 magic；完整性只有在两个槽的总长度正确时才能确认。
        FSIZE_t left = size - i * SECTOR;
        UINT n = left < SECTOR ? (UINT)left : SECTOR;
        if (!read_all(&state_file, sector, n))
        {
            ok = false;
            break;
        }
        recognized |= n >= 8 && !memcmp(sector, "GCRUN002", 8);
        catalog_t slot;
        if (size == 2u * SECTOR && decode(&slot, manifest) && (slot.seq & 1u) == i &&
            (!found || (int32_t)(slot.seq-out->seq) > 0))
        {
            *out = slot;
            found = true;
        }
    }
    if (f_close(&state_file) != FR_OK || !ok)
        return SLOT_IO;
    if (found)
        return SLOT_FOUND;
    return manifest && !recognized ? SLOT_FOREIGN : SLOT_CORRUPT;
}

/** @brief 按轮号定位清单；已有但标识和目录不匹配的文件不得覆盖或删除。 */
static int manifest_for(uint32_t id, char path[48], catalog_t *out)
{
    snprintf(path, 48, ROOT "/%08" PRIX32 "/RUN.MF", id);
    int result = read_slots(path, true, out);
    return result == SLOT_FOUND && out->id != id ? SLOT_CORRUPT : result;
}

/** @brief 先创建并同步两个扇区后才发布清单名；掉电留下的临时文件保留原样。 */
static bool create_manifest(const char *path, catalog_t entry)
{
    char temp[48];
    FRESULT fr = FR_EXIST;
    for (unsigned i = 0; fr == FR_EXIST && i < 0x10000u; ++i)
    {
        snprintf(temp, sizeof temp, ROOT "/%08" PRIX32 "/MF%04X.NEW", entry.id, i);
        fr = f_open(&state_file, temp, FA_CREATE_NEW | FA_WRITE);
    }
    if (fr != FR_OK)
        return fail(fr);
    entry.seq = 0;
    (void)encode(entry, true);
    bool ok = write_all(&state_file, sector, SECTOR);
    memset(sector, 0, SECTOR);
    ok = ok && write_all(&state_file, sector, SECTOR);
    fr = f_close(&state_file);
    if (fr != FR_OK)
        return fail(fr);
    if (!ok)
        return false;
    fr = f_rename(temp, path);
    return fr == FR_OK || fail(fr);
}

/** @brief 验证新轮在根提交前预留的第二扇区。仅匹配本轮号和 CRC，错误时不认领。 */
static bool is_reservation(const char *path, uint32_t id)
{
    if (f_open(&state_file, path, FA_READ) != FR_OK)
        return false;
    bool ok = f_size(&state_file) == 2u * SECTOR && f_lseek(&state_file, SECTOR) == FR_OK &&
              read_all(&state_file, sector, SECTOR) && !memcmp(sector, "GCPREP02", 8) &&
              get32(sector+8) == id && get32(sector+12) == crc_update(0, sector, 12);
    return f_close(&state_file) == FR_OK && ok;
}

/** @brief 使轮目录能独立恢复。原有 OPEN 位于另一个扇区，即使盘满仍能提交 READY。 */
static bool persist_manifest(catalog_t entry)
{
    char path[48];
    catalog_t old;
    int present = manifest_for(entry.id, path, &old);
    if ((present == SLOT_FOREIGN || present == SLOT_CORRUPT) && is_reservation(path, entry.id))
    {
        // 根已认领该轮。先保留第二槽的预约写第一槽 OPEN，再以 READY 替换预约。
        // 两步均只覆盖预分配扇区；掉电后根仍保管权威前缀，成功后两个槽均可识别。
        old = entry;
        old.phase = PH_OPEN;
        old.seq = 0;
        if (!write_slot(path, old, true))
            return false;
        present = SLOT_FOUND;
    }
    if (present < 0)
        return fail(FR_INVALID_OBJECT);
    if (present == 0)
    {
        // OPEN 意图可能早于轮目录创建就遇掉电；只有零字节的已知轮可以补建目录。
        char dir[48];
        path_for(dir, entry.id, NULL);
        FILINFO stat;
        FRESULT fr = f_stat(dir, &stat);
        if (fr == FR_NO_FILE && !entry.size && !entry.parts)
            fr = f_mkdir(dir);
        if (fr != FR_OK)
            return fail(fr);
        return create_manifest(path, entry);
    }
    if (old.phase == PH_READY)
        return (old.size == entry.size && old.crc == entry.crc && old.flags == entry.flags &&
               old.parts == entry.parts && old.time_flags == entry.time_flags &&
               old.start_us == entry.start_us && old.end_us == entry.end_us &&
               old.start_utc_us == entry.start_utc_us && old.end_utc_us == entry.end_utc_us) ||
               fail(FR_INVALID_OBJECT);
    if (old.phase != PH_OPEN)
        return fail(FR_INVALID_OBJECT);
    entry.seq = old.seq+1u;
    return write_slot(path, entry, true);
}

/** @brief 构造一个分段所有权头，不把其他文件的名字当作删除授权。 */
static void segment_header(uint32_t index)
{
    memset(sector, 0, SECTOR);
    memcpy(sector, "GCSEG001", 8);
    put32(sector+8, meta.id); put32(sector+12, index); put32(sector+16, TF_SEGMENT_FRAMES);
    put32(sector+20, crc_update(0, sector, 20));
}

/** @brief 打开并验证已有段，保留句柄以实现连续读取。 */
static bool open_reader(uint32_t id, uint32_t index)
{
    if (opened && !writing && segment_owner == id && segment_no == index)
        return true;
    if (!close_segment())
        return false;
    char path[48];
    path_for(path, id, &index);
    FRESULT fr = f_open(&segment, path, FA_READ);
    if (fr != FR_OK)
        return fail(fr);
    opened = true;
    segment_no = index;
    segment_owner = id;
    if (read_all(&segment, sector, SECTOR) && !memcmp(sector, "GCSEG001", 8) &&
        get32(sector+8) == id && get32(sector+12) == index &&
        get32(sector+16) == TF_SEGMENT_FRAMES && get32(sector+20) == crc_update(0, sector, 20))
        return true;
    close_segment();
    return fail(FR_INVALID_OBJECT);
}

/** @brief 打开新段，只允许创建；先记意图后写头，完整头落盘后才接收第一帧。 */
static bool new_segment(uint32_t index)
{
    if (!close_segment())
        return false;
    char path[48];
    path_for(path, meta.id, &index);
    FILINFO stat;
    FRESULT fr = f_stat(path, &stat);
    if (fr != FR_NO_FILE)
        return fail(fr);
    catalog_t next = meta;
    next.parts = index + 1u;
    next.size = info.size;
    next.crc = info.crc;
    if (!save(next))
        return false;
    fr = f_open(&segment, path, FA_CREATE_NEW | FA_WRITE);
    if (fr != FR_OK)
        return fail(fr);
    opened = writing = true;
    segment_no = index;
    segment_owner = meta.id;
    segment_header(index);
    return write_all(&segment, sector, SECTOR) && f_sync(&segment) == FR_OK;
}

/** @brief 帧 CRC 绑定轮号、物理段号、段内序号以及全部 248 B 原件。 */
static uint32_t frame_crc(void)
{
    uint8_t key[8];
    put32(key, segment_owner);
    put32(key+4, segment_no);
    return crc_update(crc_update(0, key, sizeof key), frame, BLOCK+4);
}

/** @brief 读取段内一帧；区分 I/O 错误与末帧撕裂，避免吞掉中间损坏。 */
static bool load_frame(uint32_t index, bool *bad)
{
    *bad = false;
    if (cached && cached_frame == index)
        return true;
    cached = false;
    FSIZE_t pos = SECTOR + index * FRAME;
    if ((f_tell(&segment) != pos && f_lseek(&segment, pos) != FR_OK) || !read_all(&segment, frame, FRAME))
        return false;
    if (get32(frame+BLOCK) != index || get32(frame+BLOCK+4) != frame_crc())
    {
        *bad = true;
        return false;
    }
    cached_frame = index;
    cached = true;
    return true;
}

/** @brief 从 OPEN 最近一次已同步的检查点恢复有效前缀；掉电时不恢复写入。 */
static bool recover_open(void)
{
    uint64_t first = meta.size / BLOCK;
    info.flags |= RUN_END_RECOVERED;
    for (uint32_t i = (uint32_t)(first / TF_SEGMENT_FRAMES); i < meta.parts; ++i)
    {
        char path[48];
        path_for(path, meta.id, &i);
        FILINFO stat;
        FRESULT fr = f_stat(path, &stat);
        uint32_t start = (uint32_t)(first % TF_SEGMENT_FRAMES);
        // 新段意图落盘但文件尚未创建；已有检查点不得无故丢失数据。
        if (fr == FR_NO_FILE && !start && i+1 == meta.parts)
            break;
        if (fr == FR_OK && stat.fsize < SECTOR && !start && i+1 == meta.parts)
        {
            // 新段头尚未完整落盘，保留该文件，不把它列入回收授权。
            meta.parts = i;
            break;
        }
        if (fr != FR_OK || !open_reader(meta.id, i))
            return false;
        uint32_t bytes = (uint32_t)f_size(&segment) - SECTOR;
        uint32_t frames = bytes / FRAME;
        if (frames > TF_SEGMENT_FRAMES || start > frames ||
            (i+1 < meta.parts && bytes != TF_SEGMENT_FRAMES * FRAME))
            return fail(FR_INVALID_OBJECT);
        for (uint32_t j = start; j < frames; ++j)
        {
            bool damaged;
            if (!load_frame(j, &damaged))
            {
                if (!damaged || j+1 != frames || i+1 != meta.parts)
                    return false;
                info.flags |= RUN_END_IO;
                break;
            }
            info.crc = crc_update(info.crc, frame, BLOCK);
            info.size += BLOCK;
        }
        first = 0;
    }
    return close_segment();
}

/** @brief 只按提交的删除意图移除本轮所列且所有权头匹配的分段；掉电可重复。 */
static bool remove_parts(void)
{
    char path[48];
    FILINFO stat;
    bool owned_directory = false;
    for (uint32_t i = 0; i < meta.parts; ++i)
    {
        path_for(path, meta.id, &i);
        FRESULT fr = f_stat(path, &stat);
        if (fr == FR_NO_FILE || fr == FR_NO_PATH)
            continue;
        if (fr != FR_OK || !open_reader(meta.id, i) || !close_segment())
            return false;
        owned_directory = true;
        fr = f_unlink(path);
        if (fr != FR_OK)
            return fail(fr);
    }
    // 仅回收本轮自己的清单；未通过标识校验的同名文件留给卡主。
    catalog_t manifest;
    int present = manifest_for(meta.id, path, &manifest);
    if ((present == SLOT_FOREIGN || present == SLOT_CORRUPT) && is_reservation(path, meta.id))
    {
        // 已提交删除的根明确认领了预留文件；空轮或未封轮也能回收已分配簇。
        manifest = (catalog_t){.phase=PH_OPEN};
        present = SLOT_FOUND;
    }
    if (present == SLOT_IO || present == SLOT_CORRUPT)
        return fail(present == SLOT_IO ? FR_DISK_ERR : FR_INVALID_OBJECT);
    if (present == 1)
    {
        // READY 必须属于已确认的同一原件。根 READY 刚提交就掉电时，独立清单可能还在 OPEN。
        if (manifest.phase != PH_OPEN && (manifest.phase != PH_READY ||
            manifest.size != meta.size || manifest.crc != meta.crc))
            return fail(FR_INVALID_OBJECT);
        owned_directory = true;
        FRESULT removed = f_unlink(path);
        if (removed != FR_OK)
            return fail(removed);
    }
    path_for(path, meta.id, NULL);
    FRESULT fr = f_stat(path, &stat);
    if (fr == FR_OK && owned_directory && (stat.fattrib & AM_DIR))
        fr = f_unlink(path);
    // 非空轮目录可能有用户文件；保留目录，不递归删除。
    if (fr != FR_OK && fr != FR_NO_FILE && fr != FR_NO_PATH && fr != FR_DENIED)
        return fail(fr);
    catalog_t next = meta;
    next.phase = PH_EMPTY;
    next.parts = 0;
    if (!save(next))
        return false;
    info = (run_store_info_t){.medium=RUN_MEDIA_TF, .state=RUN_STORE_EMPTY, .id=meta.id};
    media = SAMPLE_MEDIA_READY;
    return true;
}

/** @brief 将根事务或轮清单转换为同一份有线只读描述，所有长度、端点均无截断。 */
static tf_archive_desc_t descriptor(const catalog_t *entry)
{
    return (tf_archive_desc_t){
        .info={.state=RUN_STORE_READY, .id=entry->id, .medium=RUN_MEDIA_TF, .size=entry->size,
               .crc=entry->crc, .flags=(uint8_t)entry->flags, .partial=entry->flags != 0},
        .start_us=entry->start_us, .end_us=entry->end_us, .start_utc_us=entry->start_utc_us,
        .end_utc_us=entry->end_utc_us, .time_flags=(uint8_t)entry->time_flags};
}

/** @brief 判断根槽是否负责可导出的当前轮；调用者须先确认处于空闲状态。 */
static bool has_head(void)
{
    return meta.phase == PH_OPEN || meta.phase == PH_READY;
}

/** @brief 以轮号读取根或独立清单；外来文件等同缺轮，保留 I/O 与清单损坏的区别。 */
static int lookup(uint32_t id, catalog_t *out)
{
    if (!id || !have_catalog || (meta.phase == PH_DELETE && meta.id == id))
        return 0;
    if (has_head() && meta.id == id)
    {
        *out = meta;
        return 1;
    }
    char path[48];
    int result = manifest_for(id, path, out);
    if (result == SLOT_FOUND && out->phase != PH_READY)
        return SLOT_CORRUPT;
    return result == SLOT_FOREIGN ? SLOT_MISSING : result;
}

bool tf_archive_describe(uint32_t id, tf_archive_desc_t *out)
{
    catalog_t entry;
    if (!out || info.state != RUN_STORE_READY || lookup(id, &entry) != 1)
        return false;
    *out = descriptor(&entry);
    return true;
}

/** @brief 只解析八位大写十六进制轮目录；跳过其他用户自己的文件和目录。 */
static uint32_t directory_id(const char *name)
{
    if (strlen(name) != 8)
        return 0;
    uint32_t id = 0;
    for (unsigned i = 0; i < 8; ++i)
    {
        unsigned digit = (unsigned char)name[i];
        if (digit >= '0' && digit <= '9')
            digit -= '0';
        else if (digit >= 'A' && digit <= 'F')
            digit = digit - 'A' + 10u;
        else
            return 0;
        id = (id << 4) | digit;
    }
    return id;
}

/** @brief 结束枚举，目录项变化、换卡或另一次从头枚举后不可复用活句柄。 */
static bool close_listing(void)
{
    FRESULT fr = list_cursor ? f_closedir(&listing) : FR_OK;
    list_cursor = 0;
    return fr == FR_OK;
}

int tf_archive_next(uint32_t cursor, uint32_t *next_cursor, tf_archive_desc_t *out)
{
    if (!out || !next_cursor || cursor == UINT32_MAX ||
        info.state == RUN_STORE_WRITING || info.state == RUN_STORE_FAULT)
        return RUN_LIST_ERROR;
    if (!have_catalog)
        return RUN_LIST_END;
    // 首项保留给根事务，兼容只有根槽或建轮时掉电尚无目录的旧轮。
    if (!cursor)
    {
        if (!close_listing())
            return RUN_LIST_ERROR;
        cursor = 1;
        if (has_head())
        {
            *out = descriptor(&meta);
            *next_cursor = cursor;
            return RUN_LIST_ITEM;
        }
    }
    FILINFO item;
    if (list_cursor != cursor)
    {
        if (!close_listing() || f_opendir(&listing, ROOT) != FR_OK)
            return RUN_LIST_ERROR;
        list_cursor = 1;
    }
    for (;;)
    {
        FRESULT fr = f_readdir(&listing, &item);
        if (fr != FR_OK || !item.fname[0])
        {
            bool closed = close_listing();
            return fr == FR_OK && closed ? RUN_LIST_END : RUN_LIST_ERROR;
        }
        // 同序 NEXT 继续迭代；重新挂载后按条目号重定位，FAT32 单目录条目数有界。
        if (++list_cursor <= cursor || !(item.fattrib & AM_DIR))
            continue;
        uint32_t id = directory_id(item.fname);
        if (!id || id > meta.high_id || (has_head() && id == meta.id))
            continue;
        catalog_t entry;
        int hit = lookup(id, &entry);
        if (hit == SLOT_CORRUPT)
        {
            // 目录项与损坏已在本次读取中确定。只公布轮号，将完整数据留在卡上。
            *out = (tf_archive_desc_t){.info={.state=RUN_STORE_FAULT, .id=id, .medium=RUN_MEDIA_TF}};
            *next_cursor = list_cursor;
            return RUN_LIST_SKIP;
        }
        if (hit < 0)
        {
            close_listing();
            return RUN_LIST_ERROR;
        }
        if (hit == SLOT_FOUND)
        {
            *out = descriptor(&entry);
            *next_cursor = list_cursor;
            return RUN_LIST_ITEM;
        }
    }
}

/** @brief 删除回执所在根槽不占默认导出项，从历史独立清单选择首项。 */
static bool select_default(void)
{
    tf_archive_desc_t desc;
    uint32_t cursor = 0;
    int hit;
    // STATUS 只选择可导出的轮；NEXT 仍从头逐项报告所有损坏轮号。
    do
    {
        hit = tf_archive_next(cursor, &cursor, &desc);
    } while (hit == RUN_LIST_SKIP);
    if (!close_listing() || hit < 0)
    {
        info.state = RUN_STORE_FAULT;
        return fail(FR_DISK_ERR);
    }
    if (hit == RUN_LIST_ITEM)
        info = desc.info;
    return true;
}

uint32_t tf_archive_watermark(void) { return have_catalog ? meta.high_id : 0; }

/** @brief 兼容曾先发布 GCARCH02 OPEN 再分配目录的版本。未取得任何清单的首个意图回退到相邻根槽。 */
static bool recover_admission(void)
{
    if (meta.phase != PH_OPEN || meta.parts || meta.size || meta.flags ||
        !(meta.time_flags & TF_START_MONO))
        return true; /* GCARCH01 的已受理零字节轮没有时间字段，保留原有语义。 */
    char path[48];
    catalog_t previous;
    int found = manifest_for(meta.id, path, &previous);
    if (found != SLOT_MISSING)
        return found != SLOT_IO || fail(FR_DISK_ERR);
    // 旧版只有在创建 RUN.MF 成功后才返回开轮成功。此前掉电或分配失败不能成为新档案。
    FRESULT fr = f_open(&state_file, CATALOG, FA_READ);
    if (fr != FR_OK)
        return fail(fr);
    uint32_t seq = meta.seq - 1u;
    bool ok = f_lseek(&state_file, (seq & 1u) * SECTOR) == FR_OK &&
              read_all(&state_file, sector, SECTOR) && decode(&previous, false) &&
              previous.seq == seq && previous.high_id < meta.id;
    if (f_close(&state_file) != FR_OK || !ok)
        return fail(FR_INVALID_OBJECT);
    meta = previous; /* 保持只读；下一次显式事务交替覆盖被撤回的意图。 */
    return true;
}

bool tf_archive_init(void)
{
    // 挂载使旧句柄失效；启动及空闲探卡都不向可能已替换的卡同步旧缓存。
    opened = writing = cached = have_catalog = writable = false;
    read_snapshot = (run_store_info_t){0};
    list_cursor = 0;
    info = (run_store_info_t){.medium=RUN_MEDIA_TF, .state=RUN_STORE_FAULT};
    meta = (catalog_t){0};
    FRESULT fr = f_mount(&fs, "0:", 1);
    if (fr != FR_OK || fs.fs_type != FS_FAT32)
        return fail(fr);
    writable = !(disk_status(0) & STA_PROTECT);
    media = writable ? SAMPLE_MEDIA_READY : SAMPLE_MEDIA_READ_ONLY;
    FILINFO stat;
    fr = f_stat(ROOT, &stat);
    if (fr == FR_NO_FILE)
    {
        info.state = RUN_STORE_EMPTY;
        return true; /* 只读发现空卡，第一次实际开轮时才创建目录。 */
    }
    if (fr != FR_OK || !(stat.fattrib & AM_DIR))
        return fail(fr);
    have_catalog = read_slots(CATALOG, false, &meta) == 1;
    if (!have_catalog)
        return fail(FR_INVALID_OBJECT);
    if (!recover_admission())
        return false;
    info.id = meta.id;
    if (meta.phase == PH_EMPTY)
    {
        info.state = RUN_STORE_EMPTY;
        return select_default();
    }
    if (meta.phase == PH_DELETE)
    {
        // 写保护时不重放删除；仍可只读访问其他已经封存的轮。
        info.state = RUN_STORE_EMPTY;
        if (writable && !remove_parts())
        {
            info.state = RUN_STORE_FAULT;
            return false;
        }
        return select_default();
    }
    info.size = meta.size;
    info.crc = meta.crc;
    info.flags = (uint8_t)meta.flags;
    if (meta.phase == PH_OPEN && !recover_open())
        return false;
    // 扫描只更新内存前缀，读卡不会为了补写结束时间或清单而写卡。
    meta.size = info.size;
    meta.crc = info.crc;
    meta.flags = info.flags;
    info.state = RUN_STORE_READY;
    info.partial = info.flags != 0;
    return true;
}

/** @brief 新卡只创建全新命名空间；预分配双槽确保盘满时仍能持久化 READY 和删除回执。 */
static bool create_catalog(void)
{
    // 首次建档在独占的临时目录完成，只有一份可重挂载的 EMPTY 目录才进入正式名字。
    // 掉电遗留的暂存目录不含任何轮数据；跳过已有名字，避免改动用户或未知文件。
    char temporary[16], path[32];
    FRESULT fr = FR_EXIST;
    for (unsigned i = 0; fr == FR_EXIST && i < 0x100000u; ++i)
    {
        snprintf(temporary, sizeof temporary, "0:/GCI%05X", i);
        fr = f_mkdir(temporary);
    }
    if (fr != FR_OK)
        return fail(fr);
    snprintf(path, sizeof path, "%s/STATE.BIN", temporary);
    fr = f_open(&state_file, path, FA_CREATE_NEW | FA_WRITE);
    if (fr != FR_OK)
        return fail(fr);
    (void)encode((catalog_t){.phase=PH_EMPTY}, false);
    bool ok = write_all(&state_file, sector, SECTOR);
    memset(sector, 0, SECTOR);
    ok = ok && write_all(&state_file, sector, SECTOR);
    fr = f_close(&state_file);
    if (fr != FR_OK)
        return fail(fr);
    if (!ok)
        return false;
    fr = f_rename(temporary, ROOT);
    return fr == FR_OK ? tf_archive_init() : fail(fr);
}

/** @brief 替换根事务前发布原轮的独立清单，包括旧版根槽和掉电恢复的 OPEN。 */
static bool preserve_head(void)
{
    if (!has_head())
        return true;
    catalog_t head = meta;
    head.phase = PH_READY;
    return persist_manifest(head);
}

/** @brief 在临时 8.3 目录中分配完整清单，再发布轮号目录。任一步分配失败均不改根事务。 */
static bool reserve_run(uint32_t id)
{
    char dest[48], temp[48], path[64];
    path_for(dest, id, NULL);
    FILINFO stat;
    FRESULT fr = f_stat(dest, &stat);
    if (fr == FR_OK)
    {
        // 上次可能在发布目录之后、根提交之前掉电。只复用带本轮预留标记的未发布清单。
        catalog_t old;
        char mf[48];
        if ((stat.fattrib & AM_DIR) && manifest_for(id, mf, &old) == SLOT_FOREIGN &&
            is_reservation(mf, id))
            return true;
        return fail(FR_EXIST);
    }
    if (fr != FR_NO_FILE)
        return fail(fr);
    // 非数字暂存目录不会成为历史轮。遇到掉电残留或用户同名目录时另取新名字。
    for (unsigned i = 0; i < 0x100000u; ++i)
    {
        snprintf(temp, sizeof temp, ROOT "/GCP%05X.NEW", i);
        fr = f_mkdir(temp);
        if (fr != FR_EXIST)
            break;
    }
    if (fr != FR_OK)
        return fail(fr);
    snprintf(path, sizeof path, "%s/RUN.MF", temp);
    fr = f_open(&state_file, path, FA_CREATE_NEW | FA_WRITE);
    if (fr != FR_OK)
    {
        (void)f_unlink(temp); /* 非递归，只尝试回收本次新建的空目录。 */
        return fail(fr);
    }
    memset(sector, 0, SECTOR);
    bool ok = write_all(&state_file, sector, SECTOR);
    memcpy(sector, "GCPREP02", 8);
    put32(sector+8, id);
    put32(sector+12, crc_update(0, sector, 12));
    ok = ok && write_all(&state_file, sector, SECTOR);
    fr = f_close(&state_file);
    if (fr == FR_OK && ok && is_reservation(path, id))
    {
        fr = f_rename(temp, dest);
        if (fr == FR_OK)
            return true;
        // 重命名出现 I/O 错时两项可能共享簇链，留给重新挂载，不能 unlink 原名。
        return fail(fr);
    }
    (void)f_unlink(path); /* 此路径由本次 FA_CREATE_NEW 独占创建。 */
    (void)f_unlink(temp);
    return !ok && fr == FR_OK ? false : fail(fr == FR_OK ? FR_DISK_ERR : fr);
}

bool tf_archive_begin(uint32_t id)
{
    if ((info.state != RUN_STORE_EMPTY && info.state != RUN_STORE_READY) || !writable)
        return false;
    if (!id || id <= meta.high_id)
        return fail(FR_INVALID_PARAMETER);
    archive_clock_snapshot_t start = archive_clock_snapshot();
    close_listing();
    read_snapshot = (run_store_info_t){0};
    if (!close_segment() || !preserve_head())
        return false;
    if (!have_catalog && !create_catalog())
        return false;
    if (!reserve_run(id))
        return false;
    catalog_t entry = {.phase=PH_OPEN, .id=id, .start_us=start.mono_us,
        .start_utc_us=start.utc_valid ? start.utc_us : 0,
        .time_flags=TF_START_MONO | (start.utc_valid ? TF_START_UTC : 0)};
    // OPEN 是最后一步；根槽预先分配，成功后无任何目录、文件或簇需要创建。
    if (!save(entry))
    {
        // FatFs 可能在根扇区已落盘后报告同步失败。仅经重新挂载确认同一意图才受理。
        uint8_t failure = media;
        if (!tf_archive_init() || meta.phase != PH_OPEN || meta.id != id ||
            meta.parts || meta.size || meta.start_us != entry.start_us)
        {
            media = failure;
            return false;
        }
        meta.flags = 0;
    }
    info = (run_store_info_t){.state=RUN_STORE_WRITING, .id=id, .medium=RUN_MEDIA_TF};
    media = SAMPLE_MEDIA_WRITING;
    return true;
}

bool tf_archive_append(const uint8_t block[BLOCK])
{
    if (info.state != RUN_STORE_WRITING || media != SAMPLE_MEDIA_WRITING || !block)
        return false;
    uint64_t index = info.size / BLOCK;
    uint32_t within = (uint32_t)(index % TF_SEGMENT_FRAMES);
    if (!within && !new_segment((uint32_t)(index / TF_SEGMENT_FRAMES)))
        goto cut;
    memcpy(frame, block, BLOCK);
    put32(frame+BLOCK, within);
    put32(frame+BLOCK+4, frame_crc());
    if (!write_all(&segment, frame, FRAME))
        goto cut;
    if ((within+1) % SYNC_FRAMES == 0 && f_sync(&segment) != FR_OK)
        goto cut;
    info.size += BLOCK;
    info.crc = crc_update(info.crc, block, BLOCK);
    if ((within+1) % CHECKPOINT_FRAMES == 0)
    {
        catalog_t next = meta;
        next.size = info.size;
        next.crc = info.crc;
        if (!save(next))
            goto cut;
    }
    return true;
cut:
    if (media == SAMPLE_MEDIA_WRITING)
        media = SAMPLE_MEDIA_IO;
    info.flags |= media == SAMPLE_MEDIA_FULL ? RUN_END_FULL : RUN_END_IO;
    return false;
}

bool tf_archive_mark_cut(uint8_t flag)
{
    if (info.state != RUN_STORE_WRITING)
        return false;
    info.flags |= flag;
    catalog_t next = meta; /* 保留上次已经同步的字节检查点。 */
    next.flags |= info.flags;
    return save(next);
}

/** @brief 共用封存事务，end 为所属轮实际采集终点；写者同步尾段后才发布两个 READY 槽。 */
static bool finish(uint8_t flags, archive_clock_snapshot_t end)
{
    if (info.state != RUN_STORE_WRITING)
        return false;
    flags |= info.flags;
    // 写失败时以重新挂载后实际可读的前缀为准；常规停车只需同步尾段。
    bool closed = close_segment();
    if (!closed || (flags & (RUN_END_IO | RUN_END_FULL)))
    {
        uint32_t id = info.id;
        if (!tf_archive_init() || info.id != id || meta.phase != PH_OPEN)
            return false;
        flags |= info.flags & RUN_END_IO; /* 保留扫描实际发现的损坏末帧。 */
        if (!closed)
            flags |= RUN_END_IO;
    }
    catalog_t next = meta;
    next.phase = PH_READY;
    next.size = info.size;
    next.crc = info.crc;
    next.flags = flags;
    next.end_us = end.mono_us;
    next.end_utc_us = end.utc_valid ? end.utc_us : 0;
    next.time_flags |= TF_END_MONO | (end.utc_valid ? TF_END_UTC : 0);
    if (!save(next))
        return false;
    info.state = RUN_STORE_READY;
    info.flags = flags;
    info.partial = flags != 0;
    if (!persist_manifest(meta))
        return false;
    media = flags & RUN_END_IO ? SAMPLE_MEDIA_IO :
            flags & RUN_END_FULL ? SAMPLE_MEDIA_FULL : SAMPLE_MEDIA_READY;
    return true;
}

bool tf_archive_finish(uint8_t flags)
{
    return finish(flags, archive_clock_snapshot());
}

bool tf_archive_finish_at(uint8_t flags, uint64_t end_mono_us)
{
    archive_clock_snapshot_t end = archive_clock_snapshot();
    // 单调端点都来自同一上电周期，反向或未来时间不能用于封存。
    if (info.state != RUN_STORE_WRITING || end_mono_us < meta.start_us || end_mono_us > end.mono_us)
        return false;
    uint64_t delay_us = end.mono_us - end_mono_us;
    end.mono_us = end_mono_us;
    // 用封存时已校准 UTC 回推到停止接收时刻，早于 Unix 纪元则仅保留单调端点。
    end.utc_valid = end.utc_valid && end.utc_us >= delay_us;
    end.utc_us = end.utc_valid ? end.utc_us - delay_us : 0;
    return finish(flags, end);
}

bool tf_archive_read(uint32_t id, uint64_t offset, uint8_t *out, uint8_t n)
{
    if (info.state != RUN_STORE_READY || !id || (n && !out))
        return false;
    if (id != read_snapshot.id)
    {
        tf_archive_desc_t desc;
        if (!tf_archive_describe(id, &desc))
            return false;
        read_snapshot = desc.info;
    }
    if (offset > read_snapshot.size || n > read_snapshot.size-offset)
        return false;
    while (n)
    {
        uint64_t index = offset / BLOCK;
        uint32_t within = (uint32_t)(offset % BLOCK);
        bool bad;
        if (!open_reader(id, (uint32_t)(index / TF_SEGMENT_FRAMES)) ||
            !load_frame((uint32_t)(index % TF_SEGMENT_FRAMES), &bad))
            return false;
        uint32_t count = BLOCK-within;
        if (count > n)
            count = n;
        memcpy(out, frame+within, count);
        offset += count;
        out += count;
        n -= (uint8_t)count;
    }
    return true;
}

bool tf_archive_was_deleted(uint32_t id, uint64_t size, uint32_t crc)
{
    return have_catalog && id && id == meta.deleted_id &&
           size == meta.deleted_size && crc == meta.deleted_crc;
}

bool tf_archive_delete(uint32_t id, uint64_t size, uint32_t crc)
{
    // 新的挂载核实当前插卡的凭据；不以拔卡前缓存授权删除。
    if (info.state == RUN_STORE_WRITING || !id || !tf_archive_init())
        return false;
    if (tf_archive_was_deleted(id, size, crc))
        return true;
    catalog_t next;
    if (!writable || info.state != RUN_STORE_READY || lookup(id, &next) != 1 ||
        size != next.size || crc != next.crc)
        return false;
    if (id != meta.id && !preserve_head())
        return false;
    next.phase = PH_DELETE;
    if (!save(next))
        return false;
    info.state = RUN_STORE_FAULT; /* 待确认回收结束前不允许再次读取或开轮。 */
    return remove_parts() && select_default();
}

run_store_info_t tf_archive_info(void) { return info; }
uint8_t tf_archive_media_state(void) { return media; }
uint8_t tf_archive_cut_flags(void) { return info.flags; }
