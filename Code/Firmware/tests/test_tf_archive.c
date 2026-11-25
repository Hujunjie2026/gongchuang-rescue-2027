/** @file test_tf_archive.c @brief 真实 FatFs R0.12c + 内存 FAT32 盘的归档事务回归，见 tf_archive.h。 */
#include "tf_archive.h"
#include "sample_log.h"
#include "tf_volume_host.h"
#include "ff.h"
#include "diskio.h"
#include "unity.h"
#include <string.h>

static uint8_t block[248];
static const char keep[] = "team file";
static bool protect;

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
    protect = false;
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
    TEST_ASSERT_FALSE(tf_archive_begin(10));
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

/** @brief 单机运行全套 FAT32 事务和故障注入。 */
int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_segments_and_replay);
    RUN_TEST(test_full_card_seals_prefix);
    RUN_TEST(test_power_cut_during_delete);
    RUN_TEST(test_unknown_namespace);
    RUN_TEST(test_protected_card);
    RUN_TEST(test_first_run_power_cuts);
    return UNITY_END();
}
