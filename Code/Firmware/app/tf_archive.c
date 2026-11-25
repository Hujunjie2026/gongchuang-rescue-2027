/** @file tf_archive.c
 * @brief T7 FAT32 档案：0:/GCARCH1/STATE.BIN 两个独立的 512 B 校验槽，目录/轮号/分段均为 8.3。
 * 分段头标记所有者，其后每帧为 248 B 原文、段内序号和 CRC32。逻辑导出只包含原文。
 * OPEN 在写数据前持久化，READY 在数据同步后提交，DELETE 在删除首段前提交。
 * R0.12c f_write 可能成功但短写（满盘）；f_sync 推进可恢复前缀。见 FatFs doc/write、doc/sync。
 * 所有 FIL/FATFS 均只由 run_store 的当前所有者访问，不在采集中重挂载。
 */
#include "tf_archive.h"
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
} catalog_t;
static FATFS fs;
static FIL state_file, segment;
static catalog_t meta;
static run_store_info_t info;
static uint8_t media, sector[SECTOR], frame[FRAME];
static bool have_catalog, writable, opened, writing, cached;
static uint32_t segment_no, cached_frame;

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
static bool decode(catalog_t *m)
{
    if (memcmp(sector, "GCARCH01", 8) || get32(sector+40) != crc_update(0, sector, 40))
        return false;
    *m = (catalog_t){.seq=get32(sector+8), .phase=get32(sector+12), .id=get32(sector+16),
        .parts=get32(sector+20), .crc=get32(sector+24), .flags=get32(sector+28),
        .size=get32(sector+32) | ((uint64_t)get32(sector+36) << 32)};
    return m->phase >= PH_EMPTY && m->phase <= PH_DELETE && m->flags <= UINT8_MAX &&
           (m->phase == PH_EMPTY || m->id) && m->size % BLOCK == 0 &&
           (m->phase == PH_EMPTY || m->size / BLOCK <= (uint64_t)m->parts * TF_SEGMENT_FRAMES);
}

/** @brief 按小端固定宽度编码一个完整目录扇区，返回用于回读对照的正文 CRC。 */
static uint32_t encode(catalog_t next)
{
    memset(sector, 0, sizeof sector);
    memcpy(sector, "GCARCH01", 8);
    put32(sector+8, next.seq); put32(sector+12, next.phase); put32(sector+16, next.id);
    put32(sector+20, next.parts); put32(sector+24, next.crc); put32(sector+28, next.flags);
    put32(sector+32, (uint32_t)next.size); put32(sector+36, (uint32_t)(next.size >> 32));
    const uint32_t checksum = crc_update(0, sector, 40);
    put32(sector+40, checksum);
    return checksum;
}

/** @brief 交替覆盖预分配槽，写穿并独立读回后才发布新状态；失败不得继续改介质。 */
static bool save(catalog_t next)
{
    next.seq = meta.seq + 1u;
    const uint32_t checksum = encode(next);
    FSIZE_t pos = (next.seq & 1u) * SECTOR;
    FRESULT fr = f_open(&state_file, CATALOG, FA_READ | FA_WRITE);
    if (fr != FR_OK)
        return fail(fr);
    fr = f_lseek(&state_file, pos);
    bool ok = fr == FR_OK && write_all(&state_file, sector, SECTOR);
    FRESULT closed = f_close(&state_file);
    if (closed != FR_OK || fr != FR_OK)
        return fail(closed != FR_OK ? closed : fr);
    if (!ok)
        return false;
    fr = f_open(&state_file, CATALOG, FA_READ);
    if (fr != FR_OK)
        return fail(fr);
    catalog_t back;
    ok = f_lseek(&state_file, pos) == FR_OK && read_all(&state_file, sector, SECTOR) &&
         decode(&back) && get32(sector+40) == checksum;
    if (f_close(&state_file) != FR_OK || !ok)
        return fail(FR_DISK_ERR);
    meta = next;
    return true;
}

/** @brief 路径仅从受校验轮号和段序号生成；NULL 索引生成本轮目录。 */
static void path_for(char path[48], const uint32_t *part)
{
    if (part)
        snprintf(path, 48, ROOT "/%08" PRIX32 "/%08" PRIX32 ".SEG", meta.id, *part);
    else
        snprintf(path, 48, ROOT "/%08" PRIX32, meta.id);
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
static bool open_reader(uint32_t index)
{
    if (opened && !writing && segment_no == index)
        return true;
    if (!close_segment())
        return false;
    char path[48];
    path_for(path, &index);
    FRESULT fr = f_open(&segment, path, FA_READ);
    if (fr != FR_OK)
        return fail(fr);
    opened = true;
    segment_no = index;
    if (read_all(&segment, sector, SECTOR) && !memcmp(sector, "GCSEG001", 8) &&
        get32(sector+8) == meta.id && get32(sector+12) == index &&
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
    path_for(path, &index);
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
    segment_header(index);
    return write_all(&segment, sector, SECTOR) && f_sync(&segment) == FR_OK;
}

/** @brief 帧 CRC 绑定轮号、物理段号、段内序号以及全部 248 B 原件。 */
static uint32_t frame_crc(void)
{
    uint8_t key[8];
    put32(key, meta.id);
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
        path_for(path, &i);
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
        if (fr != FR_OK || !open_reader(i))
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
    for (uint32_t i = 0; i < meta.parts; ++i)
    {
        path_for(path, &i);
        FRESULT fr = f_stat(path, &stat);
        if (fr == FR_NO_FILE || fr == FR_NO_PATH)
            continue;
        if (fr != FR_OK || !open_reader(i) || !close_segment())
            return false;
        fr = f_unlink(path);
        if (fr != FR_OK)
            return fail(fr);
    }
    path_for(path, NULL);
    FRESULT fr = f_stat(path, &stat);
    if (fr == FR_OK && (stat.fattrib & AM_DIR))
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

bool tf_archive_init(void)
{
    // 挂载使旧句柄失效；启动及空闲探卡都不向可能已替换的卡同步旧缓存。
    opened = writing = cached = have_catalog = writable = false;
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
    fr = f_open(&state_file, CATALOG, FA_READ);
    if (fr != FR_OK)
        return fail(fr);
    bool ok = f_size(&state_file) == 2u * SECTOR;
    catalog_t slot;
    for (unsigned i = 0; ok && i < 2; ++i)
    {
        ok = read_all(&state_file, sector, SECTOR);
        if (ok && decode(&slot) && (slot.seq & 1u) == i &&
            (!have_catalog || (int32_t)(slot.seq - meta.seq) > 0))
        {
            meta = slot;
            have_catalog = true;
        }
    }
    if (f_close(&state_file) != FR_OK || !ok || !have_catalog)
        return fail(FR_INVALID_OBJECT);
    info.id = meta.id;
    if (meta.phase == PH_EMPTY)
    {
        info.state = RUN_STORE_EMPTY;
        return true;
    }
    if (meta.phase == PH_DELETE)
        return writable && remove_parts();
    info.size = meta.size;
    info.crc = meta.crc;
    info.flags = (uint8_t)meta.flags;
    if (meta.phase == PH_OPEN && !recover_open())
        return false;
    info.state = RUN_STORE_READY;
    info.partial = info.flags != 0;
    media = writable ? SAMPLE_MEDIA_PENDING : SAMPLE_MEDIA_READ_ONLY;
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
    (void)encode((catalog_t){.phase=PH_EMPTY});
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

bool tf_archive_begin(uint32_t id)
{
    if (info.state != RUN_STORE_EMPTY || !writable)
        return false;
    if (!id || id <= meta.id)
        return fail(FR_INVALID_PARAMETER);
    if (!have_catalog && !create_catalog())
        return false;
    char path[48];
    snprintf(path, sizeof path, ROOT "/%08" PRIX32, id);
    FILINFO stat;
    FRESULT fr = f_stat(path, &stat);
    if (fr != FR_NO_FILE)
        return fail(fr);
    if (!save((catalog_t){.phase=PH_OPEN, .id=id}))
        return false;
    // 持久化开轮后才分配目录；若此处断电，恢复为空的部分轮，可显式归档。
    fr = f_mkdir(path);
    if (fr != FR_OK)
        return fail(fr);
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

bool tf_archive_finish(uint8_t flags)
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
        if (!closed)
            flags |= RUN_END_IO;
    }
    catalog_t next = meta;
    next.phase = PH_READY;
    next.size = info.size;
    next.crc = info.crc;
    next.flags = flags;
    if (!save(next))
        return false;
    info.state = RUN_STORE_READY;
    info.flags = flags;
    info.partial = flags != 0;
    media = SAMPLE_MEDIA_STOPPED;
    return true;
}

bool tf_archive_read(uint32_t id, uint64_t offset, uint8_t *out, uint8_t n)
{
    if (info.state != RUN_STORE_READY || id != info.id || offset > info.size ||
        n > info.size-offset || (n && !out))
        return false;
    while (n)
    {
        uint64_t index = offset / BLOCK;
        uint32_t within = (uint32_t)(offset % BLOCK);
        bool bad;
        if (!open_reader((uint32_t)(index / TF_SEGMENT_FRAMES)) ||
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
    return have_catalog && meta.phase == PH_EMPTY && info.state == RUN_STORE_EMPTY &&
           id && id == meta.id && size == meta.size && crc == meta.crc;
}

bool tf_archive_delete(uint32_t id, uint64_t size, uint32_t crc)
{
    // 新的挂载核实当前插卡的凭据；不以拔卡前缓存授权删除。
    if (info.state == RUN_STORE_WRITING || !tf_archive_init() || !id || id != info.id)
        return false;
    if (info.state == RUN_STORE_EMPTY)
        return tf_archive_was_deleted(id, size, crc);
    if (!writable || info.state != RUN_STORE_READY || size != info.size || crc != info.crc)
        return false;
    catalog_t next = meta;
    next.phase = PH_DELETE;
    next.size = size;
    next.crc = crc;
    return save(next) && remove_parts();
}

run_store_info_t tf_archive_info(void) { return info; }
uint8_t tf_archive_media_state(void) { return media; }
uint8_t tf_archive_cut_flags(void) { return info.flags; }
