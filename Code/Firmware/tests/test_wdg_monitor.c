/**
 * @file test_wdg_monitor.c
 * @brief wdg_monitor（任务存活监视）的电脑端单元测试。
 *
 * seam：时刻（ms）作为参数传入，不依赖系统节拍（AI 自定，见提交说明）。时限取自 wdg_monitor.c 的表：
 * telemetry / vision / imu / heartbeat 1000 ms，tof 2000 ms，test 默认不监视。
 */
#include "unity.h"
#include "wdg_monitor.h"

/** @brief Unity 在每个测试前调用：每个测试自己初始化。 */
void setUp(void)
{
}

/** @brief Unity 在每个测试后调用：无资源。 */
void tearDown(void)
{
}

/**
 * @brief 让除 skip 外的全部常规任务在 now 报到。
 * @param m    监视状态
 * @param now  时刻
 * @param skip 不报到的任务（-1 = 全部报到）
 */
static void all_checkin(wdg_monitor_t *m, uint32_t now, int skip)
{
    for (int i = 0; i < WDG_TASK_TEST; i++)
    {
        if (i != skip)
        {
            wdg_checkin(m, (wdg_task_t)i, now);
        }
    }
}

/** @brief 上电宽限：3000 ms 内没人报到也不算卡死；宽限 + 1000 ms 之后第一个任务（telemetry）超时。 */
static void test_boot_grace(void)
{
    wdg_monitor_t m;
    wdg_init(&m, 100);
    TEST_ASSERT_EQUAL_INT(-1, wdg_first_stalled(&m, 100));
    TEST_ASSERT_EQUAL_INT(-1, wdg_first_stalled(&m, 100 + WDG_BOOT_GRACE_MS + 1000));
    TEST_ASSERT_EQUAL_INT(WDG_TASK_TELEMETRY, wdg_first_stalled(&m, 100 + WDG_BOOT_GRACE_MS + 1001));
}

/** @brief 都按时报到：不超时；正好等于时限也不算（> 才算）。 */
static void test_all_alive(void)
{
    wdg_monitor_t m;
    wdg_init(&m, 0);
    all_checkin(&m, 5000, -1);
    TEST_ASSERT_EQUAL_INT(-1, wdg_first_stalled(&m, 6000));
}

/** @brief 一个任务卡住：imu 1001 ms 没报到 → 返回 imu；tof 时限 2000 ms，1500 ms 时还不算。 */
static void test_one_task_stalled(void)
{
    wdg_monitor_t m;
    wdg_init(&m, 0);
    all_checkin(&m, 5000, -1);
    all_checkin(&m, 6000, WDG_TASK_IMU);
    TEST_ASSERT_EQUAL_INT(-1, wdg_first_stalled(&m, 6000));
    TEST_ASSERT_EQUAL_INT(WDG_TASK_IMU, wdg_first_stalled(&m, 6001));

    wdg_init(&m, 0);
    all_checkin(&m, 5000, -1);
    all_checkin(&m, 6500, WDG_TASK_TOF);
    TEST_ASSERT_EQUAL_INT(-1, wdg_first_stalled(&m, 6500));
    TEST_ASSERT_EQUAL_INT(WDG_TASK_TOF, wdg_first_stalled(&m, 7001));
}

/** @brief 节拍计数回绕（0xFFFFFF00 → 0x100）不影响判定。 */
static void test_tick_wraparound(void)
{
    wdg_monitor_t m;
    wdg_init(&m, 0);
    all_checkin(&m, 0xFFFFFF00u, -1);
    TEST_ASSERT_EQUAL_INT(-1, wdg_first_stalled(&m, 0x00000100u));       // 过了 512 ms
    TEST_ASSERT_EQUAL_INT(WDG_TASK_TELEMETRY, wdg_first_stalled(&m, 0x00000400u)); // 过了 1280 ms
}

/** @brief 测试假任务：默认不监视；打开后 timeout 内不超时，之后报 test（其他任务都正常时）。 */
static void test_arm_test_task(void)
{
    wdg_monitor_t m;
    wdg_init(&m, 0);
    all_checkin(&m, 10000, -1);
    TEST_ASSERT_EQUAL_INT(-1, wdg_first_stalled(&m, 10000));
    wdg_arm_test(&m, 10000, 500);
    all_checkin(&m, 10500, -1);
    TEST_ASSERT_EQUAL_INT(-1, wdg_first_stalled(&m, 10500));
    all_checkin(&m, 10501, -1);
    TEST_ASSERT_EQUAL_INT(WDG_TASK_TEST, wdg_first_stalled(&m, 10501));
}

/** @brief 名字表与越界保护。 */
static void test_names(void)
{
    TEST_ASSERT_EQUAL_STRING("imu", wdg_task_name(WDG_TASK_IMU));
    TEST_ASSERT_EQUAL_STRING("test", wdg_task_name(WDG_TASK_TEST));
    TEST_ASSERT_EQUAL_STRING("?", wdg_task_name(-1));
    TEST_ASSERT_EQUAL_STRING("?", wdg_task_name(WDG_TASK_COUNT));
}

/** @brief 测试入口。 @return Unity 失败计数 */
int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_boot_grace);
    RUN_TEST(test_all_alive);
    RUN_TEST(test_one_task_stalled);
    RUN_TEST(test_tick_wraparound);
    RUN_TEST(test_arm_test_task);
    RUN_TEST(test_names);
    return UNITY_END();
}
