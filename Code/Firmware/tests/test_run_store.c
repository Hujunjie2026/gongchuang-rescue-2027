/** @file test_run_store.c
 * @brief 单轮 NOR 日志主机测试。模拟 W25Q16 只可 1→0 编程、4 KiB 擦除及任一写步骤掉电。
 * 格式与所有权边界见 app/run_store.c；无硬件、无线或 RTOS 依赖。
 */
#include "run_store.h"
#include "w25q16.h"
#include "unity.h"

bool host_seed_old_firmware;
void sample_host_reset_card(void);
#include <string.h>

#define OWNED (512u * 1024u)
#define DATA_BASE (2u * W25Q16_SECTOR)
static uint8_t nor[OWNED], snapshot[OWNED];
static uint8_t record[64];
static unsigned mutations, erases, cut_at;
static bool reject_read, chip_present, cut_after;

/** @brief 每例独立空白介质；样本为 00..3F，外部 zlib CRC32 金值见测试断言。 */
void setUp(void)
{
    memset(nor, 0xFF, sizeof nor);
    for (unsigned i = 0; i < sizeof record; ++i)
        record[i] = (uint8_t)i;
    host_seed_old_firmware = true;
    sample_host_reset_card();
#ifdef SAMPLE_LOG_HOST_TEST
    // 本例重置了卡及模拟调度器；即使上一例断言打断写任务，也归还其介质所有权。
    run_store_tf_closed();
#endif
    chip_present = true;
    reject_read = cut_after = false;
    mutations = erases = cut_at = 0;
}
/** @brief 全部存储操作的地址断言在替身入口执行。 */
void tearDown(void) {}

/** @brief 模拟本板实测的三字节 JEDEC ID。 */
bool w25q16_read_jedec_id(uint8_t id[3])
{
    memcpy(id, "\xef\x40\x15", 3);
    return chip_present;
}
/** @brief 模拟本板身份检查，驱动 ID 细节不属于存储格式。 */
bool w25q16_jedec_id_ok(const uint8_t id[3]) { return memcmp(id, "\xef\x40\x15", 3) == 0; }

/** @brief 读模拟 NOR；未知读错与全 FF 分开，可核对不会据此格式化。 */
bool w25q16_read(uint32_t addr, uint8_t *buf, size_t n)
{
    if (addr >= OWNED || n > OWNED - addr)
        UnityFail("read outside log partition", __LINE__);
    if (reject_read)
        return false;
    memcpy(buf, nor + addr, n);
    return true;
}

/** @brief 编程模拟含中断时的前缀和仅部分位落地的提交字节；也可注入落地后丢应答。 */
bool w25q16_program(uint32_t addr, const uint8_t *buf, size_t n)
{
    if (addr >= OWNED || n > OWNED - addr)
        UnityFail("program outside log partition", __LINE__);
    bool cut = ++mutations == cut_at;
    size_t written = cut && !cut_after ? n / 2u : n;
    for (size_t i = 0; i < written; ++i)
        nor[addr + i] &= buf[i];
    if (cut && !cut_after && n == 1u)
        nor[addr] &= 0xF0u;
    return !cut;
}

/** @brief 模拟整扇区擦除，掉电留下半个擦除态扇区，要求恢复能安全重做。 */
bool w25q16_erase_sector(uint32_t addr)
{
    if (addr >= OWNED || addr % W25Q16_SECTOR != 0u)
        UnityFail("erase outside log partition or unaligned", __LINE__);
    bool cut = ++mutations == cut_at;
    ++erases;
    memset(nor + addr, 0xFF, cut && !cut_after ? W25Q16_SECTOR / 2u : W25Q16_SECTOR);
    return !cut;
}

/** @brief 在刚初始化的空区开轮。 */
static void start(uint32_t id)
{
    TEST_ASSERT_TRUE(run_store_init());
    TEST_ASSERT_EQUAL_INT(RUN_STORE_EMPTY, run_store_info().state);
    TEST_ASSERT_TRUE(run_store_begin(id));
}

/** @brief 编程前后、跨样本读取、重复删除、相同内容的新轮都按凭据隔离。 */
static void test_lifecycle_and_identity(void)
{
    start(9);
    TEST_ASSERT_FALSE(run_store_append(record, 63u));
    TEST_ASSERT_FALSE(run_store_append(NULL, 64u));
    TEST_ASSERT_TRUE(run_store_append(record, 64u));
    TEST_ASSERT_EQUAL_HEX32(0x100ECE8Cu, run_store_info().crc); /* zlib.crc32(bytes(range(64)))。 */
    TEST_ASSERT_TRUE(run_store_append(record, 64u));
    TEST_ASSERT_TRUE(run_store_finish(false));
    TEST_ASSERT_TRUE(run_store_init());
    run_store_info_t ready = run_store_info();
    TEST_ASSERT_EQUAL_INT(RUN_STORE_READY, ready.state);
    TEST_ASSERT_FALSE(ready.partial);
    TEST_ASSERT_EQUAL_UINT32(128u, ready.size);
    TEST_ASSERT_FALSE(run_store_begin(10));
    uint8_t out[80];
    TEST_ASSERT_TRUE(run_store_read(9, 48, out, 80));
    TEST_ASSERT_EQUAL_MEMORY(record + 48, out, 16);
    TEST_ASSERT_EQUAL_MEMORY(record, out + 16, 64);
    TEST_ASSERT_FALSE(run_store_read(8, 0, out, 1));
    TEST_ASSERT_FALSE(run_store_read(9, UINT32_MAX, out, 1));
    TEST_ASSERT_FALSE(run_store_read(9, 128, out, 1));
    TEST_ASSERT_TRUE(run_store_read(9, 128, NULL, 0));

    unsigned before = mutations;
    TEST_ASSERT_FALSE(run_store_delete(8, ready.size, ready.crc));
    TEST_ASSERT_FALSE(run_store_delete(9, ready.size - 1u, ready.crc));
    TEST_ASSERT_FALSE(run_store_delete(9, ready.size, ready.crc ^ 1u));
    TEST_ASSERT_EQUAL_UINT(before, mutations);
    TEST_ASSERT_TRUE(run_store_delete(9, ready.size, ready.crc));
    TEST_ASSERT_TRUE(run_store_init());
    TEST_ASSERT_EQUAL_UINT32(9u, run_store_info().id);
    before = mutations;
    TEST_ASSERT_TRUE(run_store_delete(9, ready.size, ready.crc));
    TEST_ASSERT_FALSE(run_store_delete(9, ready.size, ready.crc ^ 1u));
    TEST_ASSERT_EQUAL_UINT(before, mutations);
    TEST_ASSERT_FALSE(run_store_begin(9));
    TEST_ASSERT_FALSE(run_store_begin(1));
    TEST_ASSERT_TRUE(run_store_begin(10));
    TEST_ASSERT_TRUE(run_store_append(record, 64u));
    TEST_ASSERT_TRUE(run_store_append(record, 64u));
    TEST_ASSERT_TRUE(run_store_finish(true));
    TEST_ASSERT_TRUE(run_store_init());
    TEST_ASSERT_TRUE(run_store_info().partial);
    TEST_ASSERT_FALSE(run_store_delete(9, ready.size, ready.crc));
    TEST_ASSERT_TRUE(run_store_read(10, 0, out, 64));
}

/** @brief 模拟未落盘、半写和已落盘但未回执；重启只发布完整记录，禁止覆盖待取。 */
static void test_recover_interrupted_append(void)
{
    start(2);
    TEST_ASSERT_TRUE(run_store_append(record, 64u));
    memcpy(snapshot, nor, OWNED);
    // 先分别在实际写入点掉电。每次从新开的 WRITING 状态发起，init 用来模拟重启。
    for (unsigned step = 1; step <= 2; ++step)
        for (unsigned after = 0; after < 2; ++after)
        {
            memset(nor, 0xFF, OWNED);
            cut_at = 0;
            start(2);
            TEST_ASSERT_TRUE(run_store_append(record, 64u));
            cut_at = mutations + step;
            cut_after = after != 0;
            TEST_ASSERT_FALSE(run_store_append(record, 64u));
            TEST_ASSERT_EQUAL_INT(RUN_STORE_FAULT, run_store_info().state);
            TEST_ASSERT_TRUE(run_store_init());
            run_store_info_t ready = run_store_info();
            TEST_ASSERT_EQUAL_INT(RUN_STORE_READY, ready.state);
            TEST_ASSERT_TRUE(ready.partial);
            TEST_ASSERT_EQUAL_UINT32(step == 2u && after ? 128u : 64u, ready.size);
            TEST_ASSERT_FALSE(run_store_begin(3));
            TEST_ASSERT_TRUE(run_store_delete(ready.id, ready.size, ready.crc));
            TEST_ASSERT_EACH_EQUAL_HEX8(0xFFu, nor + DATA_BASE, W25Q16_SECTOR);
        }
    // 完整提交但尚未调用 finish 时掉电，也应交出完整前缀。
    memcpy(nor, snapshot, OWNED);
    TEST_ASSERT_TRUE(run_store_init());
    TEST_ASSERT_EQUAL_UINT32(64u, run_store_info().size);
    TEST_ASSERT_TRUE(run_store_info().partial);
}

/** @brief 从删除意图的正文直至旧元数据最后一擦，逐项注入中断，验证意图边界和续删。 */
static void test_restart_every_delete_step(void)
{
    start(11);
    // 超过一个数据扇区，使断电重启时覆盖部分已擦、部分未擦的状态。
    for (unsigned i = 0; i < 40; ++i)
        TEST_ASSERT_TRUE(run_store_append(record, 64u));
    TEST_ASSERT_TRUE(run_store_finish(false));
    run_store_info_t ready = run_store_info();
    memcpy(snapshot, nor, OWNED);
    unsigned before = mutations;
    TEST_ASSERT_TRUE(run_store_delete(11, ready.size, ready.crc));
    unsigned steps = mutations - before;
    for (unsigned step = 1; step <= steps; ++step)
        for (unsigned after = 0; after < 2; ++after)
        {
            memcpy(nor, snapshot, OWNED);
            cut_at = 0;
            TEST_ASSERT_TRUE(run_store_init());
            cut_at = mutations + step;
            cut_after = after != 0;
            TEST_ASSERT_FALSE(run_store_delete(11, ready.size, ready.crc));
            TEST_ASSERT_TRUE(run_store_init());
            if (step < 2u || (step == 2u && !after))
            {
                TEST_ASSERT_EQUAL_INT(RUN_STORE_READY, run_store_info().state);
                TEST_ASSERT_EQUAL_UINT32(ready.crc, run_store_info().crc);
                TEST_ASSERT_TRUE(run_store_delete(11, ready.size, ready.crc));
            }
            TEST_ASSERT_EQUAL_INT(RUN_STORE_EMPTY, run_store_info().state);
            TEST_ASSERT_EQUAL_UINT32(11u, run_store_info().id);
            TEST_ASSERT_EACH_EQUAL_HEX8(0xFFu, nor + DATA_BASE, OWNED - DATA_BASE);
            TEST_ASSERT_TRUE(run_store_begin(12));
            TEST_ASSERT_FALSE(run_store_delete(11, ready.size, ready.crc));
        }
}

/** @brief 检查首次认领、整区空闲核验、芯片读错和已提交记录损坏均不会擦除未知资料。 */
static void test_fail_closed(void)
{
    nor[OWNED - 1u] = 0x19;
    TEST_ASSERT_FALSE(run_store_init());
    TEST_ASSERT_EQUAL_UINT(0u, mutations);
    TEST_ASSERT_EQUAL_HEX8(0x19, nor[OWNED - 1u]);
    nor[OWNED - 1u] = 0xFF;
    reject_read = true;
    TEST_ASSERT_FALSE(run_store_init());
    reject_read = false;
    chip_present = false;
    TEST_ASSERT_FALSE(run_store_init());
    TEST_ASSERT_EQUAL_UINT(0u, mutations);
    chip_present = true;
    start(5);
    TEST_ASSERT_TRUE(run_store_append(record, 64u));
    nor[DATA_BASE + 1u] ^= 1u;
    unsigned before = mutations;
    TEST_ASSERT_FALSE(run_store_init());
    TEST_ASSERT_EQUAL_INT(RUN_STORE_FAULT, run_store_info().state);
    TEST_ASSERT_FALSE(run_store_delete(5, 0, 0));
    TEST_ASSERT_EQUAL_UINT(before, mutations);
}

/** @brief 已认领的空轮出现不明备用扇区数据仍须保留；已封轮后出现未知后缀也禁止擦。 */
static void test_unexpected_data_after_claim(void)
{
    TEST_ASSERT_TRUE(run_store_init());
    nor[W25Q16_SECTOR + 95u] = 0x4Du;
    TEST_ASSERT_FALSE(run_store_init());
    TEST_ASSERT_EQUAL_HEX8(0x4Du, nor[W25Q16_SECTOR + 95u]);
    TEST_ASSERT_EQUAL_UINT(0u, erases);
    nor[W25Q16_SECTOR + 95u] = 0xFFu;
    start(2);
    TEST_ASSERT_TRUE(run_store_append(record, 64));
    TEST_ASSERT_TRUE(run_store_finish(false));
    run_store_info_t ready = run_store_info();
    nor[DATA_BASE + 511u] = 0;
    TEST_ASSERT_FALSE(run_store_delete(2, ready.size, ready.crc));
    TEST_ASSERT_EQUAL_UINT(0u, erases);
}

/** @brief 开轮与收尾时分别中断，未提交 BEGIN 可重试；有 BEGIN 的完整前缀一律可提取。 */
static void test_interrupted_begin_and_finish(void)
{
    for (unsigned step = 1; step <= 3; ++step)
        for (unsigned after = 0; after < 2; ++after)
        {
            memset(nor, 0xFF, OWNED);
            cut_at = 0;
            TEST_ASSERT_TRUE(run_store_init());
            cut_after = after != 0;
            cut_at = mutations + step;
            TEST_ASSERT_FALSE(run_store_begin(12));
            TEST_ASSERT_TRUE(run_store_init());
            if (step == 3u && after)
            {
                TEST_ASSERT_EQUAL_INT(RUN_STORE_READY, run_store_info().state);
                TEST_ASSERT_TRUE(run_store_info().partial);
            }
            else
                TEST_ASSERT_TRUE(run_store_begin(12));
        }
    for (unsigned step = 1; step <= 2; ++step)
        for (unsigned after = 0; after < 2; ++after)
        {
            memset(nor, 0xFF, OWNED);
            cut_at = 0;
            start(7);
            TEST_ASSERT_TRUE(run_store_append(record, 64));
            cut_after = after != 0;
            cut_at = mutations + step;
            TEST_ASSERT_FALSE(run_store_finish(false));
            TEST_ASSERT_TRUE(run_store_init());
            TEST_ASSERT_EQUAL_INT(RUN_STORE_READY, run_store_info().state);
            TEST_ASSERT_EQUAL_INT(!(step == 2u && after), run_store_info().partial);
            TEST_ASSERT_EQUAL_UINT32(64u, run_store_info().size);
        }
}

/** @brief 一直追加到物理边界，包含 2400 个周期样本和额外步骤样本；运动中不能擦除。 */
static void test_capacity_and_no_runtime_erase(void)
{
    start(1);
    for (unsigned i = 0; i < 4032u; ++i)
        TEST_ASSERT_TRUE(run_store_append(record, sizeof record));
    TEST_ASSERT_FALSE(run_store_append(record, sizeof record));
    TEST_ASSERT_TRUE(run_store_finish(false));
    TEST_ASSERT_EQUAL_UINT(0u, erases);
    TEST_ASSERT_TRUE(run_store_init());
    TEST_ASSERT_EQUAL_UINT32(4032u * 64u, run_store_info().size);
}

#ifdef SAMPLE_LOG_HOST_TEST
void run_sample_log_tests(void);
void run_archive_cmd_tests(void);
/** @brief 核查无卡轮/TF轮未偷偷改写 NOR 字节或元数据。 */
unsigned sample_host_nor_mutations(void) { return mutations; }
#endif

/** @brief 执行离线故障注入测试，退出码为失败数。 */
int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_lifecycle_and_identity);
    RUN_TEST(test_recover_interrupted_append);
    RUN_TEST(test_restart_every_delete_step);
    RUN_TEST(test_fail_closed);
    RUN_TEST(test_unexpected_data_after_claim);
    RUN_TEST(test_interrupted_begin_and_finish);
    RUN_TEST(test_capacity_and_no_runtime_erase);
#ifdef SAMPLE_LOG_HOST_TEST
    run_sample_log_tests();
    run_archive_cmd_tests();
#endif
    return UNITY_END();
}
