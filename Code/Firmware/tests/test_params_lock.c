/** @file test_params_lock.c
 * @brief 真实参数表、双扇区记录及 KEY0 锁的交错测试（params.h、CONTEXT.md「一键启动」）。
 * 只替换任务调度、互斥锁和 Flash I/O；不靠宿主机线程时序，注入点每次相同。
 */
#include <string.h>
#include "unity.h"
#include "cmsis_os.h"
#include "param_blob.h"
#include "params.h"
#include "params_boot.h"
#include "safety_task.h"
#include "task.h"
#include "w25q16.h"

static match_lock_t key;
static bool held, pending, start_at_acquire, start_at_read, start_after_check;
static unsigned deferred, reads, erases;
static int32_t gain_at_start;
static bool route_owns_motor;
bool motor_route_owned(void) { return route_owns_motor; }
static uint8_t sectors[2][PARAM_BLOB_MAX_LEN];

/** @brief 投递按键完整的消抖采样；记录进入比赛瞬间可见的参数值。 */
static void start_match(void)
{
    for (unsigned sample = 0; sample < MATCH_KEY_ARM_MS; ++sample)
        match_lock_key_sample(&key, false);
    for (unsigned sample = 0; sample < MATCH_KEY_PRESS_MS; ++sample)
        match_lock_key_sample(&key, true);
    for (unsigned sample = 0; sample < MATCH_KEY_RELEASE_MS; ++sample)
        match_lock_key_sample(&key, false);
    TEST_ASSERT_EQUAL(MODE_MATCH, key.mode);
    TEST_ASSERT_TRUE(params_get(PARAM_SPD_KP, &gain_at_start));
}

/** @brief 返回采样时的模式；允许测试安排 safety 在检查和提交之间抢占。 */
run_mode_t safety_mode(void)
{
    run_mode_t observed = key.mode;
    if (start_after_check)
    {
        start_after_check = false;
        if (deferred) pending = true;
        else start_match();
    }
    return observed;
}

/** @brief 模拟禁止任务切换，允许嵌套。 */
void host_defer_switch(void) { ++deferred; }

/** @brief 在最外层恢复调度时投递 KEY0；返回 0 表示桩已处理切换。 */
int host_resume_switch(void)
{
    if (--deferred == 0 && pending)
    {
        pending = false;
        start_match();
    }
    return 0;
}

/** @brief 返回唯一的主机锁句柄，attr 是固件传入的锁属性。 */
osMutexId_t osMutexNew(const osMutexAttr_t *attr) { (void)attr; return &held; }

/** @brief 模拟等待锁时发生启动；不可在暂停调度期间阻塞。 */
int osMutexAcquire(osMutexId_t mutex, uint32_t timeout)
{
    (void)mutex; (void)timeout;
    TEST_ASSERT_FALSE(held);
    TEST_ASSERT_EQUAL_UINT(0, deferred);
    if (start_at_acquire) { start_at_acquire = false; start_match(); }
    held = true;
    return 0;
}

/** @brief 释放唯一的参数锁。 */
int osMutexRelease(osMutexId_t mutex) { (void)mutex; held = false; return 0; }

/** @brief 读取 A/B 扇区的记录，可在读期间注入 KEY0；Flash I/O 不可阻塞调度。 */
bool w25q16_read(uint32_t addr, uint8_t *buf, size_t len)
{
    TEST_ASSERT_EQUAL_UINT(0, deferred);
    TEST_ASSERT_TRUE(held);
    TEST_ASSERT_TRUE(len <= sizeof sectors[0]);
    ++reads;
    if (start_at_read) { start_at_read = false; start_match(); }
    memcpy(buf, sectors[addr == W25Q16_SIZE - W25Q16_SECTOR], len);
    return true;
}

/** @brief 锁定的 save 不得开始擦写；统计擦除尝试，不模拟成功写盘。 */
bool w25q16_erase_sector(uint32_t addr) { (void)addr; ++erases; return false; }

/** @brief 擦除不成功时不得到达编程阶段。 */
bool w25q16_program(uint32_t addr, const uint8_t *buf, size_t len)
{
    (void)addr; (void)buf; (void)len;
    TEST_FAIL_MESSAGE("unexpected flash program");
    return false;
}

/** @brief 每例模拟一次上电，并预置一条有效的非默认增益记录。 */
void setUp(void)
{
    held = pending = start_at_acquire = start_at_read = start_after_check = false;
    reads = erases = deferred = 0;
    memset(sectors, 0xff, sizeof sectors);
    param_entry_t entry = {PARAM_SPD_KP, 321};
    TEST_ASSERT_NOT_EQUAL(0, param_blob_encode(&entry, 1, 7, sectors[0], sizeof sectors[0]));
    match_lock_init(&key);
    params_init();
}

/** @brief 每例结束必须释放所有调度保护和参数锁。 */
void tearDown(void) { TEST_ASSERT_FALSE(held); TEST_ASSERT_EQUAL_UINT(0, deferred); }

/** @brief 从真实参数表核对当前增益。 */
static void assert_gain(int32_t expected)
{
    int32_t actual = 0;
    TEST_ASSERT_TRUE(params_get(PARAM_SPD_KP, &actual));
    TEST_ASSERT_EQUAL_INT32(expected, actual);
}

/** @brief KEY0 先于启动任务：手动 load 不能冒用或消费内部机会；内部只恢复一次。 */
static void test_boot_after_key(void)
{
    start_match();
    TEST_ASSERT_FALSE(params_load());
    TEST_ASSERT_EQUAL_UINT(0, reads);
    TEST_ASSERT_TRUE(params_boot_load_once());
    assert_gain(321);
    TEST_ASSERT_FALSE(params_boot_load_once());
    TEST_ASSERT_FALSE(params_load());
    TEST_ASSERT_EQUAL_UINT(2, reads);
}

/** @brief KEY0 在读 Flash 时到达：自动恢复仍提交，手动加载不得提交。 */
static void test_key_during_boot_read(void)
{
    start_at_read = true;
    TEST_ASSERT_TRUE(params_boot_load_once());
    TEST_ASSERT_EQUAL(MODE_MATCH, key.mode);
    assert_gain(321);
}

/** @brief 手动 load 读取了有效记录，但 KEY0 已先于 RAM 提交。 */
static void test_key_during_manual_read(void)
{
    TEST_ASSERT_EQUAL(PARAMS_OK, params_set(PARAM_SPD_KP, 42));
    start_at_read = true;
    TEST_ASSERT_FALSE(params_load());
    assert_gain(42);
}

/** @brief 有效的单项写在等锁时被 KEY0 抢先；单项写、恢复默认、保存均不得越锁。 */
static void test_key_while_waiting_for_mutex(void)
{
    TEST_ASSERT_TRUE(params_load());
    start_at_acquire = true;
    TEST_ASSERT_EQUAL(PARAMS_MATCH_LOCKED, params_set(PARAM_SPD_KP, 42));
    TEST_ASSERT_FALSE(params_reset_defaults());
    TEST_ASSERT_FALSE(params_save());
    TEST_ASSERT_EQUAL_UINT(0, erases);
    assert_gain(321);
}

/** @brief KEY0 若在最终检查后就绪，成功写必须在启动瞬间已可见，而非启动后才写入。 */
static void test_set_commits_before_key(void)
{
    start_after_check = true;
    TEST_ASSERT_EQUAL(PARAMS_OK, params_set(PARAM_SPD_KP, 42));
    TEST_ASSERT_EQUAL(MODE_MATCH, key.mode);
    TEST_ASSERT_EQUAL_INT32(42, gain_at_start);
    assert_gain(42);
}

/** @brief 没有有效记录也消费内部机会，不能在比赛中用第二次启动恢复绕过锁。 */
static void test_failed_boot_is_one_shot(void)
{
    memset(sectors, 0xff, sizeof sectors);
    TEST_ASSERT_FALSE(params_boot_load_once());
    start_match();
    TEST_ASSERT_FALSE(params_boot_load_once());
    TEST_ASSERT_EQUAL_UINT(2, reads);
}

/** @brief 运行真实参数提交路径的主机回归测试。 */
/** @brief 路线已经持有电机时，不开始最长 400 ms 的参数扇区擦除。 */
static void test_route_excludes_erase(void)
{
    route_owns_motor = true;
    TEST_ASSERT_FALSE(params_save());
    TEST_ASSERT_EQUAL_UINT(0, erases);
    params_wait_store_idle();
    TEST_ASSERT_FALSE(held);
    route_owns_motor = false;
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_boot_after_key);
    RUN_TEST(test_key_during_boot_read);
    RUN_TEST(test_key_during_manual_read);
    RUN_TEST(test_key_while_waiting_for_mutex);
    RUN_TEST(test_set_commits_before_key);
    RUN_TEST(test_failed_boot_is_one_shot);
    RUN_TEST(test_route_excludes_erase);
    return UNITY_END();
}
