/** @file test_tf_archive.c @brief 真实 FatFs R0.12c + 内存 FAT32 盘的归档事务回归，见 tf_archive.h。 */
#include "tf_archive.h"
#include "archive_clock.h"
#include "sample_log.h"
#include "tf_volume_host.h"
#include "ff.h"
#include "diskio.h"
#include "unity.h"
#include <string.h>

static uint8_t block[248];
static const char keep[] = "team file";
static bool protect;
static DWORD unreadable_sector = UINT32_MAX;

/** @brief 模拟只在指定扇区读失败的卡，目录及其他轮仍正常。仅此主机测试目标使用。 */
DRESULT __real_disk_read(BYTE drive, BYTE *buf, DWORD first, UINT count);
DRESULT __wrap_disk_read(BYTE drive, BYTE *buf, DWORD first, UINT count)
{
    if (unreadable_sector >= first && unreadable_sector - first < count)
        return RES_ERROR;
    return __real_disk_read(drive, buf, first, count);
}
static archive_clock_snapshot_t now;

/** @brief 注入两个确定的时间端点，便于区分封存时间和重新挂载的时间。 */
archive_clock_snapshot_t archive_clock_snapshot(void) { return now; }

/** @brief 只给本目标的 FatFs 查询增加写保护开关，其余读写仍使用项目真实内存盘。 */
DSTATUS __real_disk_status(BYTE drive);
DSTATUS __wrap_disk_status(BYTE drive)
{
    return __real_disk_status(drive) | (protect ? STA_PROTECT : 0u);
}

/** @brief 每例创建独立内存卷，无实际磁盘访问。 */
void setUp(void)
{
    tf_volume_reset();
    unreadable_sector = UINT32_MAX;
    protect = false;
    now = (archive_clock_snapshot_t){0};
    TEST_ASSERT_TRUE(tf_archive_init());
    for (unsigned i = 0; i < sizeof block; ++i)
        block[i] = (uint8_t)i;
}
/** @brief 断电用例通过重新挂载丢弃旧句柄。 */
void tearDown(void) {}

/** @brief 创建用户测试文件，已存在则报错，内容含末尾零字节。 */
static void make_keep(const char *path)
{
    FIL f;
    UINT n;
    TEST_ASSERT_EQUAL_INT(FR_OK, f_open(&f, path, FA_WRITE | FA_CREATE_NEW));
    TEST_ASSERT_EQUAL_INT(FR_OK, f_write(&f, keep, sizeof keep, &n));
    TEST_ASSERT_EQUAL_UINT(sizeof keep, n);
    TEST_ASSERT_EQUAL_INT(FR_OK, f_close(&f));
}

/** @brief 重新打开并逐字节核对同目录或根目录中的无关文件。 */
static void check_keep(const char *path)
{
    FIL f;
    UINT n;
    char back[sizeof keep];
    TEST_ASSERT_EQUAL_INT(FR_OK, f_open(&f, path, FA_READ));
    TEST_ASSERT_EQUAL_INT(FR_OK, f_read(&f, back, sizeof back, &n));
    TEST_ASSERT_EQUAL_UINT(sizeof keep, n);
    TEST_ASSERT_EQUAL_MEMORY(keep, back, n);
    TEST_ASSERT_EQUAL_INT(FR_OK, f_close(&f));
}

/** @brief 用四帧一段的测试配置写五帧，跨段读取，篡改任一凭据都不得清空。 */
static void test_segments_and_replay(void)
{
    make_keep("0:/TEAM.TXT");
    TEST_ASSERT_TRUE(tf_archive_begin(9));
    for (unsigned i = 0; i < 5; ++i)
        TEST_ASSERT_TRUE(tf_archive_append(block));
    TEST_ASSERT_TRUE(tf_archive_finish(0));
    TEST_ASSERT_TRUE(tf_archive_init());
    run_store_info_t saved = tf_archive_info();
    TEST_ASSERT_EQUAL_UINT32(1240, saved.size);
    TEST_ASSERT_EQUAL_UINT8(RUN_MEDIA_TF, saved.medium);
    uint8_t back[8];
    TEST_ASSERT_TRUE(tf_archive_read(9, 988, back, sizeof back));
    TEST_ASSERT_EQUAL_MEMORY(block+244, back, 4);
    TEST_ASSERT_EQUAL_MEMORY(block, back+4, 4);
    TEST_ASSERT_FALSE(tf_archive_begin(9));
    TEST_ASSERT_FALSE(tf_archive_read(9, (UINT64_C(1)<<32)+988, back, sizeof back));
    TEST_ASSERT_FALSE(tf_archive_delete(9, saved.size+(UINT64_C(1)<<32), saved.crc));
    TEST_ASSERT_FALSE(tf_archive_delete(10, saved.size, saved.crc));
    TEST_ASSERT_FALSE(tf_archive_delete(9, saved.size, saved.crc^1));
    make_keep("0:/GCARCH1/00000009/TEAM.TXT");
    TEST_ASSERT_TRUE(tf_archive_delete(9, saved.size, saved.crc));
    TEST_ASSERT_TRUE(tf_archive_init());
    TEST_ASSERT_EQUAL_INT(RUN_STORE_EMPTY, tf_archive_info().state);
    TEST_ASSERT_TRUE(tf_archive_delete(9, saved.size, saved.crc));
    check_keep("0:/TEAM.TXT");
    check_keep("0:/GCARCH1/00000009/TEAM.TXT");
}

/** @brief 预留小量可写簇，再以普通 FatFs 文件占满卷；归档仍能封存、导出和提交。 */
static void test_full_card_seals_prefix(void)
{
    TEST_ASSERT_TRUE(tf_archive_begin(7));
    TEST_ASSERT_TRUE(tf_archive_append(block));
    FIL filler;
    TEST_ASSERT_EQUAL_INT(FR_OK, f_open(&filler, "0:/FILLER.BIN", FA_CREATE_NEW|FA_WRITE));
    // 超出虚拟测试盘容量的 seek 仅把测试文件延展到最后一个可用簇。
    TEST_ASSERT_EQUAL_INT(FR_OK, f_lseek(&filler, 40u*1024u*1024u));
    FSIZE_t filled = f_size(&filler);
    TEST_ASSERT_TRUE(filled > 0 && filled < 40u*1024u*1024u);
    TEST_ASSERT_EQUAL_INT(FR_OK, f_close(&filler));
    unsigned accepted = 1;
    while (accepted < 12 && tf_archive_append(block))
        ++accepted;
    TEST_ASSERT_TRUE(accepted < 12);
    TEST_ASSERT_EQUAL_UINT8(SAMPLE_MEDIA_FULL, tf_archive_media_state());
    TEST_ASSERT_TRUE(tf_archive_finish(RUN_END_FULL));
    TEST_ASSERT_TRUE(tf_archive_init());
    run_store_info_t saved = tf_archive_info();
    TEST_ASSERT_EQUAL_UINT32(accepted * sizeof block, saved.size);
    TEST_ASSERT_TRUE(saved.partial && (saved.flags & RUN_END_FULL));
    TEST_ASSERT_TRUE(tf_archive_delete(7, saved.size, saved.crc));
    FILINFO stat;
    TEST_ASSERT_EQUAL_INT(FR_OK, f_stat("0:/FILLER.BIN", &stat));
    TEST_ASSERT_EQUAL_UINT32(filled, stat.fsize);
}

/** @brief 遍历删除的底层扇区写失败点；恢复结果只允许原件 READY 或已授权的 EMPTY。 */
static void test_power_cut_during_delete(void)
{
    for (int writes = 0; writes < 32; ++writes)
    {
        tf_volume_reset();
        TEST_ASSERT_TRUE(tf_archive_init());
        make_keep("0:/TEAM.TXT");
        TEST_ASSERT_TRUE(tf_archive_begin(3));
        for (unsigned i = 0; i < 5; ++i)
            TEST_ASSERT_TRUE(tf_archive_append(block));
        TEST_ASSERT_TRUE(tf_archive_finish(RUN_END_STOP));
        run_store_info_t saved = tf_archive_info();
        tf_volume_fail_after(writes);
        (void)tf_archive_delete(3, saved.size, saved.crc);
        tf_volume_fail_after(-1);
        TEST_ASSERT_TRUE(tf_archive_init());
        run_store_state_t state = tf_archive_info().state;
        TEST_ASSERT_TRUE(state == RUN_STORE_EMPTY || state == RUN_STORE_READY);
        TEST_ASSERT_TRUE(tf_archive_delete(3, saved.size, saved.crc));
        check_keep("0:/TEAM.TXT");
    }
}

/** @brief 初始化只读检查命名冲突和未知卷；保留现有根目录项及内容。 */
static void test_unknown_namespace(void)
{
    make_keep("0:/GCARCH1");
    TEST_ASSERT_FALSE(tf_archive_init());
    TEST_ASSERT_FALSE(tf_archive_begin(1));
    check_keep("0:/GCARCH1");
    tf_volume_present(false);
    TEST_ASSERT_FALSE(tf_archive_init());
    TEST_ASSERT_FALSE(tf_archive_begin(2));
}

/** @brief 写保护卡可只读导出，不能开轮或销毁；解锁后原三元组仍可使用。 */
static void test_protected_card(void)
{
    protect = true;
    TEST_ASSERT_TRUE(tf_archive_init());
    TEST_ASSERT_FALSE(tf_archive_begin(1));
    TEST_ASSERT_EQUAL_UINT8(SAMPLE_MEDIA_READ_ONLY, tf_archive_media_state());
    protect = false;
    TEST_ASSERT_TRUE(tf_archive_init());
    TEST_ASSERT_TRUE(tf_archive_begin(1));
    TEST_ASSERT_TRUE(tf_archive_append(block));
    TEST_ASSERT_TRUE(tf_archive_finish(0));
    protect = true;
    TEST_ASSERT_TRUE(tf_archive_init());
    run_store_info_t saved = tf_archive_info();
    uint8_t back[248];
    TEST_ASSERT_TRUE(tf_archive_read(1, 0, back, sizeof back));
    TEST_ASSERT_EQUAL_MEMORY(block, back, sizeof back);
    TEST_ASSERT_FALSE(tf_archive_delete(1, saved.size, saved.crc));
    protect = false;
    TEST_ASSERT_TRUE(tf_archive_delete(1, saved.size, saved.crc));
}

/** @brief 首次建目录、双槽提交、首段创建或写入时掉电，不执行未知文件修复。 */
static void test_first_run_power_cuts(void)
{
    for (int write = 0; write < 55; ++write)
    {
        tf_volume_reset();
        TEST_ASSERT_TRUE(tf_archive_init());
        make_keep("0:/TEAM.TXT");
        tf_volume_fail_after(write);
        if (tf_archive_begin(11) && tf_archive_append(block))
            (void)tf_archive_finish(0);
        tf_volume_fail_after(-1);
        TEST_ASSERT_TRUE(tf_archive_init());
        run_store_info_t saved = tf_archive_info();
        if (saved.state == RUN_STORE_READY)
        {
            TEST_ASSERT_EQUAL_UINT32(11, saved.id);
            TEST_ASSERT_TRUE(saved.size == 0 || saved.size == sizeof block);
            if (saved.size)
            {
                uint8_t back[248];
                TEST_ASSERT_TRUE(tf_archive_read(11, 0, back, sizeof back));
                TEST_ASSERT_EQUAL_MEMORY(block, back, sizeof back);
            }
            TEST_ASSERT_TRUE(tf_archive_delete(11, saved.size, saved.crc));
        }
        TEST_ASSERT_TRUE(tf_archive_begin(12));
        check_keep("0:/TEAM.TXT");
    }
}

/** @brief 生成独立的单块轮，首字节标明轮号，可验证跨轮读缓存没有串用。 */
static run_store_info_t single_run(uint32_t id)
{
    block[0] = (uint8_t)id;
    TEST_ASSERT_TRUE(tf_archive_begin(id));
    TEST_ASSERT_TRUE(tf_archive_append(block));
    TEST_ASSERT_TRUE(tf_archive_finish(0));
    return tf_archive_info();
}

/** @brief 先封两轮再填满卡，开第三轮失败后直接删除最早轮；校验第二轮及填盘文件。 */
static void test_full_before_begin_keeps_history(void)
{
    run_store_info_t first = single_run(1);
    run_store_info_t second = single_run(2);
    FIL filler;
    TEST_ASSERT_EQUAL_INT(FR_OK, f_open(&filler, "0:/FILLER.BIN", FA_CREATE_NEW | FA_WRITE));
    TEST_ASSERT_EQUAL_INT(FR_OK, f_lseek(&filler, 40u * 1024u * 1024u));
    FSIZE_t filled = f_size(&filler);
    TEST_ASSERT_EQUAL_INT(FR_OK, f_close(&filler));
    TEST_ASSERT_FALSE(tf_archive_begin(3));
    TEST_ASSERT_EQUAL_UINT8(SAMPLE_MEDIA_FULL, tf_archive_media_state());
    TEST_ASSERT_TRUE(tf_archive_init());
    tf_archive_desc_t desc;
    TEST_ASSERT_FALSE(tf_archive_describe(3, &desc));
    TEST_ASSERT_EQUAL_UINT32(2, tf_archive_watermark());
    TEST_ASSERT_TRUE(tf_archive_delete(1, first.size, first.crc));
    TEST_ASSERT_TRUE(tf_archive_init());
    TEST_ASSERT_TRUE(tf_archive_describe(2, &desc));
    TEST_ASSERT_TRUE(second.size == desc.info.size && second.crc == desc.info.crc);
    uint8_t back[248];
    TEST_ASSERT_TRUE(tf_archive_read(2, 0, back, sizeof back));
    TEST_ASSERT_EQUAL_MEMORY(block, back, sizeof back);
    FILINFO stat;
    TEST_ASSERT_EQUAL_INT(FR_OK, f_stat("0:/FILLER.BIN", &stat));
    TEST_ASSERT_EQUAL_UINT32(filled, stat.fsize);
}

/** @brief 遍历目录分配、清单预留、根槽提交的写边界。返回失败后不得枚举掉电轮。 */
static void test_admission_power_cuts(void)
{
    bool saw_reservation = false, saw_admitted = false;
    for (int cut = 0; cut < 40; ++cut)
    {
        tf_volume_reset();
        TEST_ASSERT_TRUE(tf_archive_init());
        run_store_info_t first = single_run(1);
        single_run(2);
        tf_volume_fail_after(cut);
        bool admitted = tf_archive_begin(3);
        tf_volume_fail_after(-1);
        TEST_ASSERT_TRUE(tf_archive_init());
        tf_archive_desc_t desc;
        TEST_ASSERT_EQUAL_INT(admitted, tf_archive_describe(3, &desc));
        TEST_ASSERT_EQUAL_UINT32(admitted ? 3 : 2, tf_archive_watermark());
        TEST_ASSERT_TRUE(tf_archive_delete(1, first.size, first.crc));
        TEST_ASSERT_TRUE(tf_archive_describe(2, &desc));
        if (admitted)
        {
            saw_admitted = true;
            TEST_ASSERT_TRUE(tf_archive_describe(3, &desc));
            TEST_ASSERT_TRUE(desc.info.partial && desc.info.size == 0);
            TEST_ASSERT_TRUE(tf_archive_delete(3, 0, 0));
            continue;
        }
        FILINFO stat;
        bool orphan = f_stat("0:/GCARCH1/00000003/RUN.MF", &stat) == FR_OK;
        // 先跨过一份真实预约，再以另一份预约测试同号重试。
        uint32_t next = orphan && !saw_reservation ? 4 : 3;
        saw_reservation |= orphan;
        single_run(next);
        TEST_ASSERT_TRUE(tf_archive_init());
        uint32_t cursor = 0, mask = 0;
        int result;
        while ((result = tf_archive_next(cursor, &cursor, &desc)) == 1)
        {
            TEST_ASSERT_TRUE(desc.info.id == 2 || desc.info.id == next);
            mask |= 1u << desc.info.id;
        }
        TEST_ASSERT_EQUAL_INT(0, result);
        TEST_ASSERT_EQUAL_UINT32((1u << 2) | (1u << next), mask);
    }
    TEST_ASSERT_TRUE(saw_reservation && saw_admitted);
}

/** @brief 已返回成功的零样本轮以有效根 OPEN 为准，清单丢失后仍保留轮号和恢复原因。 */
static void test_admitted_empty_run_without_manifest(void)
{
    run_store_info_t first = single_run(1);
    single_run(2);
    TEST_ASSERT_TRUE(tf_archive_begin(3));
    TEST_ASSERT_EQUAL_INT(FR_OK, f_unlink("0:/GCARCH1/00000003/RUN.MF"));
    protect = true;
    TEST_ASSERT_TRUE(tf_archive_init());
    TEST_ASSERT_EQUAL_UINT32(3, tf_archive_watermark());
    tf_archive_desc_t desc;
    TEST_ASSERT_TRUE(tf_archive_describe(3, &desc));
    TEST_ASSERT_TRUE(desc.info.partial && desc.info.flags == RUN_END_RECOVERED);
    TEST_ASSERT_TRUE(desc.info.size == 0 && desc.info.crc == 0);
    TEST_ASSERT_EQUAL_UINT8(TF_START_MONO, desc.time_flags);
    TEST_ASSERT_TRUE(tf_archive_describe(1, &desc));
    protect = false;
    TEST_ASSERT_TRUE(tf_archive_delete(1, first.size, first.crc));
    TEST_ASSERT_TRUE(tf_archive_init());
    TEST_ASSERT_TRUE(tf_archive_describe(2, &desc));
    TEST_ASSERT_TRUE(tf_archive_describe(3, &desc));
    TEST_ASSERT_TRUE(desc.info.size == 0 && desc.info.flags == RUN_END_RECOVERED);
    TEST_ASSERT_FALSE(tf_archive_begin(3));
}

/** @brief GCARCH01 单个有效根槽的零字节 OPEN 没有时间和独立清单，仍是已受理轮。 */
static void test_legacy_empty_open(void)
{
    // 旧槽向量：序号 0、OPEN=2、轮号 3、零段零字节；前 40 B 的 zlib CRC 为 7db8f42a。
    static const uint8_t old[1024] = {
        'G','C','A','R','C','H','0','1', [12]=2, [16]=3, [40]=0x2a,0xf4,0xb8,0x7d};
    TEST_ASSERT_EQUAL_INT(FR_OK, f_mkdir("0:/GCARCH1"));
    FIL file;
    UINT written;
    TEST_ASSERT_EQUAL_INT(FR_OK, f_open(&file, "0:/GCARCH1/STATE.BIN", FA_CREATE_NEW | FA_WRITE));
    TEST_ASSERT_EQUAL_INT(FR_OK, f_write(&file, old, sizeof old, &written));
    TEST_ASSERT_EQUAL_UINT(sizeof old, written);
    TEST_ASSERT_EQUAL_INT(FR_OK, f_close(&file));
    protect = true;
    TEST_ASSERT_TRUE(tf_archive_init());
    tf_archive_desc_t desc;
    TEST_ASSERT_TRUE(tf_archive_describe(3, &desc));
    TEST_ASSERT_EQUAL_UINT32(3, tf_archive_watermark());
    TEST_ASSERT_TRUE(desc.info.partial && desc.info.size == 0 && desc.info.crc == 0);
    TEST_ASSERT_EQUAL_UINT8(RUN_END_RECOVERED, desc.info.flags);
    TEST_ASSERT_EQUAL_UINT8(0, desc.time_flags);
}

/** @brief 一轮 READY 槽损坏时报告其轮号，仍能读完整后续轮；一次真实扇区读错则终止枚举。 */
static void test_skip_bad_manifest_and_continue(void)
{
    run_store_info_t first = single_run(1);
    single_run(2);
    run_store_info_t third = single_run(3);

    // 只覆盖第 1 轮 READY 槽的三个 magic 字节，保留早一代的 OPEN 和全部数据。
    const char *path = "0:/GCARCH1/00000001/RUN.MF";
    FIL f;
    UINT n;
    TEST_ASSERT_EQUAL_INT(FR_OK, f_open(&f, path, FA_WRITE));
    DWORD sector1 = f.obj.fs->database + (f.obj.sclust - 2u) * f.obj.fs->csize;
    TEST_ASSERT_EQUAL_INT(FR_OK, f_lseek(&f, 512u));
    TEST_ASSERT_EQUAL_INT(FR_OK, f_write(&f, "BAD", 3, &n));
    TEST_ASSERT_EQUAL_UINT(3, n);
    TEST_ASSERT_EQUAL_INT(FR_OK, f_close(&f));
    TEST_ASSERT_TRUE(tf_archive_init());

    tf_archive_desc_t d;
    uint32_t cursor = 0;
    TEST_ASSERT_EQUAL_INT(1, tf_archive_next(0, &cursor, &d));
    TEST_ASSERT_EQUAL_UINT32(3, d.info.id);
    uint32_t after_head = cursor;
    // 尚未取得下一目录项就拔走模拟卡，无法知道轮号，不得以 SKIP 或 END 应答。
    tf_volume_present(false);
    TEST_ASSERT_EQUAL_INT(RUN_LIST_ERROR, tf_archive_next(after_head, &cursor, &d));
    TEST_ASSERT_EQUAL_UINT32(after_head, cursor);
    tf_volume_present(true);
    TEST_ASSERT_TRUE(tf_archive_init());
    unreadable_sector = sector1;
    TEST_ASSERT_EQUAL_INT(-1, tf_archive_next(after_head, &cursor, &d));
    TEST_ASSERT_EQUAL_UINT32(after_head, cursor);
    unreadable_sector = UINT32_MAX;
    // 原游标重试；完整读到了清单，才能把该条目标为损坏并发出可推进的游标。
    TEST_ASSERT_EQUAL_INT(2, tf_archive_next(after_head, &cursor, &d));
    TEST_ASSERT_GREATER_THAN_UINT32(after_head, cursor);
    TEST_ASSERT_EQUAL_UINT32(1, d.info.id);
    TEST_ASSERT_NOT_EQUAL(RUN_STORE_READY, d.info.state);
    TEST_ASSERT_EQUAL_INT(1, tf_archive_next(cursor, &cursor, &d));
    TEST_ASSERT_EQUAL_UINT32(2, d.info.id);
    TEST_ASSERT_EQUAL_INT(0, tf_archive_next(cursor, &cursor, &d));

    uint8_t data[sizeof block];
    for (uint32_t id = 2; id <= 3; ++id)
    {
        TEST_ASSERT_TRUE(tf_archive_read(id, 0, data, sizeof data));
        block[0] = (uint8_t)id;
        TEST_ASSERT_EQUAL_MEMORY(block, data, sizeof data);
    }
    TEST_ASSERT_FALSE(tf_archive_describe(1, &d));
    TEST_ASSERT_FALSE(tf_archive_delete(1, first.size, first.crc));
    // 删去根默认轮后，重新挂载也应越过坏项选到健康轮 2。
    TEST_ASSERT_TRUE(tf_archive_delete(3, third.size, third.crc));
    TEST_ASSERT_TRUE(tf_archive_init());
    TEST_ASSERT_EQUAL_UINT32(2, tf_archive_info().id);
    FILINFO stat;
    TEST_ASSERT_EQUAL_INT(FR_OK, f_stat(path, &stat));
    TEST_ASSERT_EQUAL_INT(FR_OK, f_stat("0:/GCARCH1/00000001/00000000.SEG", &stat));
}

/** @brief 验证连续开轮、双端时间、读回、选择性回收和跨重启持久水位。 */
static void test_independent_runs(void)
{
    tf_archive_desc_t desc;
    now = (archive_clock_snapshot_t){.mono_us=UINT64_C(0x1ffffffff), .utc_us=1234};
    TEST_ASSERT_TRUE(tf_archive_begin(20));
    block[0] = 20;
    TEST_ASSERT_TRUE(tf_archive_append(block));
    now = (archive_clock_snapshot_t){.mono_us=UINT64_C(0x200000010),
        .utc_us=UINT64_C(1810000000000000), .utc_valid=true};
    TEST_ASSERT_TRUE(tf_archive_finish(0));
    run_store_info_t middle = single_run(21);
    single_run(22);
    TEST_ASSERT_TRUE(tf_archive_init());
    TEST_ASSERT_EQUAL_INT(SAMPLE_MEDIA_READY, tf_archive_media_state());
    TEST_ASSERT_TRUE(tf_archive_describe(20, &desc));
    TEST_ASSERT_EQUAL_UINT8(TF_START_MONO | TF_END_MONO | TF_END_UTC, desc.time_flags);
    TEST_ASSERT_TRUE(desc.start_us == UINT64_C(0x1ffffffff) && desc.end_us == now.mono_us);
    TEST_ASSERT_TRUE(desc.start_utc_us == 0 && desc.end_utc_us == now.utc_us);
    unsigned mask = 0;
    uint32_t cursor = 0;
    int result;
    while ((result = tf_archive_next(cursor, &cursor, &desc)) == 1)
    {
        TEST_ASSERT_TRUE(cursor && cursor != UINT32_MAX);
        TEST_ASSERT_TRUE(desc.info.id >= 20 && desc.info.id <= 22);
        unsigned bit = 1u << (desc.info.id - 20u);
        TEST_ASSERT_FALSE(mask & bit);
        mask |= bit;
        uint8_t first;
        TEST_ASSERT_TRUE(tf_archive_read(desc.info.id, 0, &first, 1));
        TEST_ASSERT_EQUAL_UINT8(desc.info.id, first);
        // 插入无写入的挂载，旧游标仍能从同一目录位置继续。
        TEST_ASSERT_TRUE(tf_archive_init());
    }
    TEST_ASSERT_EQUAL_INT(0, result);
    TEST_ASSERT_EQUAL_UINT(7, mask);
    make_keep("0:/GCARCH1/00000015/KEEP.TXT");
    TEST_ASSERT_TRUE(tf_archive_delete(21, middle.size, middle.crc));
    TEST_ASSERT_TRUE(tf_archive_init());
    TEST_ASSERT_TRUE(tf_archive_was_deleted(21, middle.size, middle.crc));
    TEST_ASSERT_FALSE(tf_archive_describe(21, &desc));
    TEST_ASSERT_TRUE(tf_archive_describe(20, &desc));
    TEST_ASSERT_TRUE(tf_archive_describe(22, &desc));
    TEST_ASSERT_EQUAL_UINT32(22, tf_archive_watermark());
    TEST_ASSERT_TRUE(tf_archive_delete(22, desc.info.size, desc.info.crc));
    TEST_ASSERT_TRUE(tf_archive_init());
    TEST_ASSERT_EQUAL_UINT32(22, tf_archive_watermark());
    TEST_ASSERT_EQUAL_UINT32(20, tf_archive_info().id);
    TEST_ASSERT_FALSE(tf_archive_begin(22));
    single_run(23);
    TEST_ASSERT_TRUE(tf_archive_delete(22, desc.info.size, desc.info.crc));
    check_keep("0:/GCARCH1/00000015/KEEP.TXT");
}

/** @brief 旧固件只有 GCARCH01 根记录；只读挂载不迁移，下一轮开始后两份原件均可导出。 */
static void test_legacy_migration_and_collision(void)
{
    // 独立向量：长度 248、内容 00..f7、zlib CRC 55991ead，旧槽校验 972227aa。
    static const uint8_t old[1024] = {
        'G','C','A','R','C','H','0','1', [12]=3,[16]=23,[20]=1,
        [24]=0xad,0x1e,0x99,0x55,[32]=248,[40]=0xaa,0x27,0x22,0x97};
    TEST_ASSERT_TRUE(tf_archive_begin(23));
    TEST_ASSERT_TRUE(tf_archive_append(block));
    TEST_ASSERT_TRUE(tf_archive_finish(0));
    TEST_ASSERT_EQUAL_INT(FR_OK, f_unlink("0:/GCARCH1/00000017/RUN.MF"));
    FIL f;
    UINT count;
    TEST_ASSERT_EQUAL_INT(FR_OK, f_open(&f, "0:/GCARCH1/STATE.BIN", FA_WRITE|FA_CREATE_ALWAYS));
    TEST_ASSERT_EQUAL_INT(FR_OK, f_write(&f, old, sizeof old, &count));
    TEST_ASSERT_EQUAL_UINT(sizeof old, count);
    TEST_ASSERT_EQUAL_INT(FR_OK, f_close(&f));
    protect = true;
    TEST_ASSERT_TRUE(tf_archive_init());
    tf_archive_desc_t desc;
    TEST_ASSERT_TRUE(tf_archive_describe(23, &desc));
    TEST_ASSERT_EQUAL_UINT8(0, desc.time_flags);
    FILINFO stat;
    TEST_ASSERT_EQUAL_INT(FR_NO_FILE, f_stat("0:/GCARCH1/00000017/RUN.MF", &stat));
    protect = false;
    TEST_ASSERT_TRUE(tf_archive_init());
    // 用户的同名清单与目标轮目录都保留；旧档保持导出能力。
    make_keep("0:/GCARCH1/00000017/RUN.MF");
    TEST_ASSERT_FALSE(tf_archive_begin(24));
    check_keep("0:/GCARCH1/00000017/RUN.MF");
    TEST_ASSERT_TRUE(tf_archive_describe(23, &desc));
    TEST_ASSERT_EQUAL_INT(FR_OK, f_rename("0:/GCARCH1/00000017/RUN.MF",
                                         "0:/GCARCH1/00000017/OTHER.MF"));
    make_keep("0:/GCARCH1/00000018");
    TEST_ASSERT_FALSE(tf_archive_begin(24));
    check_keep("0:/GCARCH1/00000018");
    single_run(25);
    TEST_ASSERT_TRUE(tf_archive_init());
    TEST_ASSERT_TRUE(tf_archive_describe(23, &desc));
    TEST_ASSERT_EQUAL_UINT8(0, desc.time_flags);
    TEST_ASSERT_EQUAL_UINT32(0x55991ead, desc.info.crc);
    uint8_t back[248];
    TEST_ASSERT_TRUE(tf_archive_read(23, 0, back, sizeof back));
    for (unsigned i = 0; i < sizeof back; ++i)
        TEST_ASSERT_EQUAL_UINT8(i, back[i]);
    TEST_ASSERT_TRUE(tf_archive_delete(23, desc.info.size, desc.info.crc));
    check_keep("0:/GCARCH1/00000017/OTHER.MF");
    check_keep("0:/GCARCH1/00000018");
}

/** @brief 第二轮掉电只恢复有效前缀，保存开始 UTC，不能用新上电周期补写结束。 */
static void test_recovered_endpoint(void)
{
    single_run(31);
    now = (archive_clock_snapshot_t){.mono_us=57, .utc_us=4567, .utc_valid=true};
    TEST_ASSERT_TRUE(tf_archive_begin(32));
    TEST_ASSERT_TRUE(tf_archive_append(block));
    now = (archive_clock_snapshot_t){.mono_us=9};
    TEST_ASSERT_TRUE(tf_archive_init());
    single_run(33);
    tf_archive_desc_t desc;
    TEST_ASSERT_TRUE(tf_archive_describe(32, &desc));
    TEST_ASSERT_TRUE(desc.info.partial && (desc.info.flags & RUN_END_RECOVERED));
    TEST_ASSERT_EQUAL_UINT8(TF_START_MONO | TF_START_UTC, desc.time_flags);
    TEST_ASSERT_TRUE(desc.start_us == 57 && desc.start_utc_us == 4567);
    TEST_ASSERT_TRUE(desc.end_us == 0 && desc.end_utc_us == 0);
    TEST_ASSERT_TRUE(tf_archive_describe(31, &desc));
}

/** @brief 分段名与已有文件冲突时不能认领；显式回收空前缀也必须保留同名原文件。 */
static void test_foreign_segment_survives_delete(void)
{
    TEST_ASSERT_TRUE(tf_archive_begin(61));
    make_keep("0:/GCARCH1/0000003D/00000000.SEG");
    TEST_ASSERT_FALSE(tf_archive_append(block));
    TEST_ASSERT_TRUE(tf_archive_finish(RUN_END_IO));
    run_store_info_t saved = tf_archive_info();
    TEST_ASSERT_TRUE(saved.size == 0 && saved.partial);
    TEST_ASSERT_TRUE(tf_archive_delete(61, saved.size, saved.crc));
    check_keep("0:/GCARCH1/0000003D/00000000.SEG");
}

/** @brief 模拟慢盘排空跨越 32 位计数回绕；以关门时刻封存单调和 UTC 两个端点。 */
static void test_finish_at_gate_close(void)
{
    uint64_t base = UINT64_C(0xfffffff0);
    now = (archive_clock_snapshot_t){.mono_us=base};
    TEST_ASSERT_TRUE(tf_archive_begin(51));
    TEST_ASSERT_TRUE(tf_archive_append(block));
    uint64_t gate = base + 100;
    uint64_t lag = (UINT64_C(1)<<32) + 23;
    now = (archive_clock_snapshot_t){.mono_us=gate+lag, .utc_us=UINT64_C(1810000000000000),
                                     .utc_valid=true};
    TEST_ASSERT_FALSE(tf_archive_finish_at(0, base-1));
    TEST_ASSERT_FALSE(tf_archive_finish_at(0, now.mono_us+1));
    TEST_ASSERT_TRUE(tf_archive_finish_at(RUN_END_STOP, gate));
    TEST_ASSERT_TRUE(tf_archive_init());
    tf_archive_desc_t desc;
    TEST_ASSERT_TRUE(tf_archive_describe(51, &desc));
    TEST_ASSERT_TRUE(desc.end_us == gate && desc.end_utc_us == now.utc_us-lag);
    TEST_ASSERT_EQUAL_UINT8(TF_START_MONO | TF_END_MONO | TF_END_UTC, desc.time_flags);
    TEST_ASSERT_EQUAL_UINT8(RUN_END_STOP, desc.info.flags);
    // 极端错误的校时早于排空耗时，UTC 下溢不能回绕为一个有效时刻。
    TEST_ASSERT_TRUE(tf_archive_begin(52));
    gate = now.mono_us;
    now.mono_us += 10;
    now.utc_us = 1;
    TEST_ASSERT_TRUE(tf_archive_finish_at(0, gate));
    TEST_ASSERT_TRUE(tf_archive_describe(52, &desc));
    TEST_ASSERT_TRUE(desc.end_us == gate && desc.end_utc_us == 0);
    TEST_ASSERT_FALSE(desc.time_flags & TF_END_UTC);
}

/** @brief 轮目录事务每个写点模拟掉电，存活的其他轮和同目录私人文件必须全部可读。 */
static void test_multirun_power_cuts(void)
{
    for (int cut = 0; cut < 64; ++cut)
    {
        tf_volume_reset();
        TEST_ASSERT_TRUE(tf_archive_init());
        single_run(41);
        run_store_info_t middle = single_run(42);
        make_keep("0:/GCARCH1/0000002A/TEAM.TXT");
        // 先切断第三轮的建轮、写段或封存，再切断对第二轮的显式回收。
        tf_volume_fail_after(cut);
        if (tf_archive_begin(43) && tf_archive_append(block))
            (void)tf_archive_finish(0);
        tf_volume_fail_after(-1);
        TEST_ASSERT_TRUE(tf_archive_init());
        tf_archive_desc_t third;
        bool third_exists = tf_archive_describe(43, &third);
        tf_volume_fail_after(cut);
        (void)tf_archive_delete(42, middle.size, middle.crc);
        tf_volume_fail_after(-1);
        TEST_ASSERT_TRUE(tf_archive_init());
        TEST_ASSERT_TRUE(tf_archive_delete(42, middle.size, middle.crc));
        uint8_t value;
        TEST_ASSERT_TRUE(tf_archive_read(41, 0, &value, 1));
        TEST_ASSERT_EQUAL_UINT8(41, value);
        tf_archive_desc_t after;
        TEST_ASSERT_EQUAL_INT(third_exists, tf_archive_describe(43, &after));
        if (third_exists)
        {
            TEST_ASSERT_TRUE(third.info.size == after.info.size);
            TEST_ASSERT_EQUAL_UINT32(third.info.crc, after.info.crc);
            TEST_ASSERT_EQUAL_UINT8(third.time_flags, after.time_flags);
            TEST_ASSERT_EQUAL_UINT8(third.info.flags, after.info.flags);
        }
        check_keep("0:/GCARCH1/0000002A/TEAM.TXT");
        single_run(44);
    }
}

/** @brief 单机运行全套 FAT32 事务和故障注入。 */
int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_segments_and_replay);
    RUN_TEST(test_full_card_seals_prefix);
    RUN_TEST(test_full_before_begin_keeps_history);
    RUN_TEST(test_admission_power_cuts);
    RUN_TEST(test_admitted_empty_run_without_manifest);
    RUN_TEST(test_legacy_empty_open);
    RUN_TEST(test_power_cut_during_delete);
    RUN_TEST(test_unknown_namespace);
    RUN_TEST(test_protected_card);
    RUN_TEST(test_first_run_power_cuts);
    RUN_TEST(test_independent_runs);
    RUN_TEST(test_skip_bad_manifest_and_continue);
    RUN_TEST(test_legacy_migration_and_collision);
    RUN_TEST(test_recovered_endpoint);
    RUN_TEST(test_multirun_power_cuts);
    RUN_TEST(test_finish_at_gate_close);
    RUN_TEST(test_foreign_segment_survives_delete);
    return UNITY_END();
}
