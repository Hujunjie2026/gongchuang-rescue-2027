/**
 * @file test_match_lock.c
 * @brief 比赛模式锁的电脑端单元测试：一键启动消抖判定、命令行把关、nRF 把关。
 *
 * seam：match_lock_key_sample(&m, pressed) 每次代表 1 ms 的一次采样；把关函数是纯函数。
 * 期望值来自 match_lock.h 文件头写明的规则（阈值 200 / 30 / 30 ms）和 nrf-link.md §3 的分区，
 * 每个场景的时间线都是手写的。
 */
#include "unity.h"
#include "match_lock.h"
#include "nrf_msg.h"

static match_lock_t m;

/** @brief 每个测试前：新的锁，调试模式、未上膛。 */
void setUp(void)
{
    match_lock_init(&m);
}

/** @brief 每个测试后：无需清理。 */
void tearDown(void)
{
}

/**
 * @brief 连续喂 n 个相同的采样。
 * @param pressed 每次采样的按键状态
 * @param n       采样个数（ms）
 * @return 这 n 次里返回 true 的次数（进入比赛模式的次数）
 */
static int feed(bool pressed, unsigned n)
{
    int entered = 0;
    for (unsigned i = 0; i < n; i++)
    {
        entered += match_lock_key_sample(&m, pressed) ? 1 : 0;
    }
    return entered;
}

/** 走完上膛 + 一次标准按压（按 100 ms），停在「刚好还差 1 ms 松开」的位置 */
static void arm_and_press(void)
{
    TEST_ASSERT_EQUAL_INT(0, feed(false, MATCH_KEY_ARM_MS));
    TEST_ASSERT_EQUAL_INT(0, feed(true, 100));
    TEST_ASSERT_EQUAL_INT(0, feed(false, MATCH_KEY_RELEASE_MS - 1));
}

/* ---------- 一键启动 ---------- */

/** @brief 初始化后是调试模式。 */
void test_init_is_debug(void)
{
    TEST_ASSERT_EQUAL(MODE_DEBUG, m.mode);
}

/** @brief 上膛、按 100 ms、松开：第 30 个松开采样进入比赛模式，且只报告一次。 */
void test_normal_press_release_enters_match_exactly_at_release_threshold(void)
{
    arm_and_press();
    TEST_ASSERT_EQUAL(MODE_DEBUG, m.mode);
    // 第 30 个松开采样触发，且只触发一次
    TEST_ASSERT_TRUE(match_lock_key_sample(&m, false));
    TEST_ASSERT_EQUAL(MODE_MATCH, m.mode);
    TEST_ASSERT_EQUAL_INT(0, feed(false, 1000));
}

/** @brief 上电就按着（或按键卡死）：松开后也不启动，因为按压发生在上膛之前。 */
void test_held_at_power_up_never_starts(void)
{
    // 上电就按着（或按键卡死）10 s，然后松开 1 s：从未上膛前的按压不算
    TEST_ASSERT_EQUAL_INT(0, feed(true, 10000));
    TEST_ASSERT_EQUAL_INT(0, feed(false, 1000));
    TEST_ASSERT_EQUAL(MODE_DEBUG, m.mode);
}

/** @brief 上膛前的按压被忽略并让上膛重新计时；上膛后的正常按压照常启动。 */
void test_press_before_armed_is_ignored_then_normal_press_works(void)
{
    // 松开 199 ms 还没上膛，此时按 100 ms 再松开：不启动，但松开重新计上膛时间
    feed(false, MATCH_KEY_ARM_MS - 1);
    feed(true, 100);
    TEST_ASSERT_EQUAL_INT(0, feed(false, MATCH_KEY_ARM_MS));
    TEST_ASSERT_EQUAL(MODE_DEBUG, m.mode);
    // 已上膛，标准按压 → 启动
    feed(true, 100);
    TEST_ASSERT_EQUAL_INT(1, feed(false, MATCH_KEY_RELEASE_MS));
}

/** @brief 上膛计时期间 1 ms 的抖动让计时从 0 重来。 */
void test_arm_counter_restarts_on_glitch(void)
{
    // 松开 150 ms，抖一下（1 ms 按下），再松开 150 ms：合计不连续，仍未上膛
    feed(false, 150);
    feed(true, 1);
    feed(false, 150);
    // 这时按 100 ms 再松开 30 ms：未上膛，不启动
    feed(true, 100);
    TEST_ASSERT_EQUAL_INT(0, feed(false, MATCH_KEY_RELEASE_MS));
    TEST_ASSERT_EQUAL(MODE_DEBUG, m.mode);
}

/** @brief 29 ms 的按压不算有效按压。 */
void test_short_press_below_threshold_does_not_count(void)
{
    feed(false, MATCH_KEY_ARM_MS);
    // 29 ms 的按压（抖动或擦碰）不算有效按压，之后再松多久也不启动
    feed(true, MATCH_KEY_PRESS_MS - 1);
    TEST_ASSERT_EQUAL_INT(0, feed(false, 1000));
    TEST_ASSERT_EQUAL(MODE_DEBUG, m.mode);
}

/** @brief 按压中途抖动：只看连续保持的部分，两段都不足 30 ms 则无效。 */
void test_bouncy_press_counts_only_continuous_part(void)
{
    feed(false, MATCH_KEY_ARM_MS);
    // 按下过程中抖动：20 ms 按、1 ms 松、29 ms 按 → 连续段都不足 30 ms
    feed(true, 20);
    feed(false, 1);
    feed(true, MATCH_KEY_PRESS_MS - 1);
    TEST_ASSERT_EQUAL_INT(0, feed(false, 1000));
    TEST_ASSERT_EQUAL(MODE_DEBUG, m.mode);
}

/** @brief 恰好 30 ms 的按压有效（阈值含端点）。 */
void test_exact_press_threshold_counts(void)
{
    feed(false, MATCH_KEY_ARM_MS);
    feed(true, MATCH_KEY_PRESS_MS);
    TEST_ASSERT_EQUAL_INT(1, feed(false, MATCH_KEY_RELEASE_MS));
}

/** @brief 松开过程中的抖动让松开计时从 0 重来。 */
void test_release_bounce_restarts_release_counter(void)
{
    arm_and_press();
    // 差 1 ms 就启动时又按下（松开过程中的抖动）：松开计时清零
    feed(true, 1);
    TEST_ASSERT_EQUAL_INT(0, feed(false, MATCH_KEY_RELEASE_MS - 1));
    TEST_ASSERT_EQUAL(MODE_DEBUG, m.mode);
    TEST_ASSERT_TRUE(match_lock_key_sample(&m, false));
    TEST_ASSERT_EQUAL(MODE_MATCH, m.mode);
}

/** @brief 长按 60 s 期间不启动，松手才启动。 */
void test_long_hold_starts_on_release(void)
{
    feed(false, MATCH_KEY_ARM_MS);
    // 按住 60 s 也不启动：一定要等松手
    TEST_ASSERT_EQUAL_INT(0, feed(true, 60000));
    TEST_ASSERT_EQUAL(MODE_DEBUG, m.mode);
    TEST_ASSERT_EQUAL_INT(1, feed(false, MATCH_KEY_RELEASE_MS));
}

/** @brief 进入比赛模式后再怎么按键都保持比赛模式，也不再报告进入。 */
void test_match_is_sticky_against_any_key_activity(void)
{
    feed(false, MATCH_KEY_ARM_MS);
    feed(true, 100);
    feed(false, MATCH_KEY_RELEASE_MS);
    // 再按几轮键：一直是比赛模式，也不再返回 true
    TEST_ASSERT_EQUAL_INT(0, feed(true, 500));
    TEST_ASSERT_EQUAL_INT(0, feed(false, 500));
    TEST_ASSERT_EQUAL_INT(0, feed(true, 500));
    TEST_ASSERT_EQUAL(MODE_MATCH, m.mode);
}

/** @brief match_lock_force 只在第一次返回 true；之后按键判定不再报告进入。 */
void test_force_enters_once(void)
{
    TEST_ASSERT_TRUE(match_lock_force(&m));
    TEST_ASSERT_EQUAL(MODE_MATCH, m.mode);
    TEST_ASSERT_FALSE(match_lock_force(&m));
    // 之后按键判定不会再报告一次进入
    TEST_ASSERT_EQUAL_INT(0, feed(false, MATCH_KEY_ARM_MS));
    TEST_ASSERT_EQUAL_INT(0, feed(true, 100));
    TEST_ASSERT_EQUAL_INT(0, feed(false, 100));
    TEST_ASSERT_EQUAL(MODE_MATCH, m.mode);
}

/* ---------- 命令行把关 ---------- */

/**
 * @brief 用最多 3 个词调用 match_gate_cli；argc 按非 NULL 的词数计算（w1 为 NULL 时忽略 w2）。
 * @param mode 模式
 * @param w0   命令名
 * @param w1   第 1 个参数或 NULL
 * @param w2   第 2 个参数或 NULL
 * @return match_gate_cli 的结果
 */
static bool gate(run_mode_t mode, char *w0, char *w1, char *w2)
{
    char *argv[3] = {w0, w1, w2};
    int argc = 1 + (w1 != NULL) + (w1 != NULL && w2 != NULL);
    return match_gate_cli(mode, argc, argv);
}

/** @brief 调试模式放行一切（包括未知命令，交给命令表报错）。 */
void test_cli_debug_allows_everything(void)
{
    TEST_ASSERT_TRUE(gate(MODE_DEBUG, "motor", "a", "100"));
    TEST_ASSERT_TRUE(gate(MODE_DEBUG, "reboot", "boot", NULL));
    TEST_ASSERT_TRUE(gate(MODE_DEBUG, "no_such_cmd", NULL, NULL));
}

/** @brief 比赛模式放行白名单里的只读查询。 */
void test_cli_match_allows_read_only_queries(void)
{
    TEST_ASSERT_TRUE(gate(MODE_MATCH, "help", NULL, NULL));
    TEST_ASSERT_TRUE(gate(MODE_MATCH, "ver", NULL, NULL));
    TEST_ASSERT_TRUE(gate(MODE_MATCH, "uptime", NULL, NULL));
    TEST_ASSERT_TRUE(gate(MODE_MATCH, "bat", NULL, NULL));
    TEST_ASSERT_TRUE(gate(MODE_MATCH, "mode", NULL, NULL));
    TEST_ASSERT_TRUE(gate(MODE_MATCH, "vlink", NULL, NULL));
    TEST_ASSERT_TRUE(gate(MODE_MATCH, "nrf", NULL, NULL));
}

/** @brief 比赛模式拒绝控制类、改状态、会抢数据的命令。 */
void test_cli_match_denies_control_and_state_changes(void)
{
    TEST_ASSERT_FALSE(gate(MODE_MATCH, "motor", "a", "100"));
    TEST_ASSERT_FALSE(gate(MODE_MATCH, "stop", NULL, NULL));
    TEST_ASSERT_FALSE(gate(MODE_MATCH, "led", "0", "on"));
    TEST_ASSERT_FALSE(gate(MODE_MATCH, "reboot", NULL, NULL));
    TEST_ASSERT_FALSE(gate(MODE_MATCH, "reboot", "boot", NULL));
    TEST_ASSERT_FALSE(gate(MODE_MATCH, "uart", "loop", "2"));
    TEST_ASSERT_FALSE(gate(MODE_MATCH, "selftest", NULL, NULL));
    // enc 会抢走编码器增量（encoder_read_delta 只能有一个读者），比赛中归控制任务
    TEST_ASSERT_FALSE(gate(MODE_MATCH, "enc", NULL, NULL));
}

/** @brief 白名单命令带参数（会改状态的写法）同样拒绝。 */
void test_cli_match_denies_query_commands_with_arguments(void)
{
    TEST_ASSERT_FALSE(gate(MODE_MATCH, "vlink", "off", NULL));
    TEST_ASSERT_FALSE(gate(MODE_MATCH, "vlink", "reset", NULL));
    TEST_ASSERT_FALSE(gate(MODE_MATCH, "mode", "match", NULL));
    TEST_ASSERT_FALSE(gate(MODE_MATCH, "nrf", "scan", NULL));
    TEST_ASSERT_FALSE(gate(MODE_MATCH, "nrf", "off", NULL));
    TEST_ASSERT_FALSE(gate(MODE_MATCH, "help", "x", NULL));
}

/** @brief 比赛模式下未知命令、前缀相似的命令名一律拒绝（默认拒绝）。 */
void test_cli_match_denies_unknown_and_prefix_lookalikes(void)
{
    TEST_ASSERT_FALSE(gate(MODE_MATCH, "no_such_cmd", NULL, NULL));
    // 精确匹配：白名单项的前缀或加后缀都不算
    TEST_ASSERT_FALSE(gate(MODE_MATCH, "ve", NULL, NULL));
    TEST_ASSERT_FALSE(gate(MODE_MATCH, "verx", NULL, NULL));
    TEST_ASSERT_FALSE(gate(MODE_MATCH, "", NULL, NULL));
}

/* ---------- nRF 把关 ---------- */

/** @brief 调试模式放行所有 nRF 消息。 */
void test_nrf_debug_allows_all(void)
{
    TEST_ASSERT_TRUE(match_gate_nrf(MODE_DEBUG, NRF_MSG_PARAM_SET));
    TEST_ASSERT_TRUE(match_gate_nrf(MODE_DEBUG, NRF_MSG_CMD_DRIVE));
    TEST_ASSERT_TRUE(match_gate_nrf(MODE_DEBUG, NRF_MSG_PING));
}

/** @brief 比赛模式丢弃 0x20–0x2F 整段（含未分配编号）。 */
void test_nrf_match_drops_whole_control_range(void)
{
    // nrf-link.md §3：0x20–0x2F 全部丢弃，包括还没分配的编号
    for (unsigned id = 0x20; id <= 0x2F; id++)
    {
        TEST_ASSERT_FALSE_MESSAGE(match_gate_nrf(MODE_MATCH, (uint8_t)id), "0x20-0x2F must drop");
    }
}

/** @brief 比赛模式只放行 PING；遥测编号、未知编号都丢弃。 */
void test_nrf_match_allows_only_ping(void)
{
    TEST_ASSERT_TRUE(match_gate_nrf(MODE_MATCH, NRF_MSG_PING));
    // 遥测编号是车发给 PC 的，PC 发来就是异常，同样丢弃；未知编号丢弃
    TEST_ASSERT_FALSE(match_gate_nrf(MODE_MATCH, NRF_MSG_TLM_STATE));
    TEST_ASSERT_FALSE(match_gate_nrf(MODE_MATCH, 0x00));
    TEST_ASSERT_FALSE(match_gate_nrf(MODE_MATCH, 0xFF));
}

/** @brief 运行全部测试。 */
int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_init_is_debug);
    RUN_TEST(test_normal_press_release_enters_match_exactly_at_release_threshold);
    RUN_TEST(test_held_at_power_up_never_starts);
    RUN_TEST(test_press_before_armed_is_ignored_then_normal_press_works);
    RUN_TEST(test_arm_counter_restarts_on_glitch);
    RUN_TEST(test_short_press_below_threshold_does_not_count);
    RUN_TEST(test_bouncy_press_counts_only_continuous_part);
    RUN_TEST(test_exact_press_threshold_counts);
    RUN_TEST(test_release_bounce_restarts_release_counter);
    RUN_TEST(test_long_hold_starts_on_release);
    RUN_TEST(test_match_is_sticky_against_any_key_activity);
    RUN_TEST(test_force_enters_once);
    RUN_TEST(test_cli_debug_allows_everything);
    RUN_TEST(test_cli_match_allows_read_only_queries);
    RUN_TEST(test_cli_match_denies_control_and_state_changes);
    RUN_TEST(test_cli_match_denies_query_commands_with_arguments);
    RUN_TEST(test_cli_match_denies_unknown_and_prefix_lookalikes);
    RUN_TEST(test_nrf_debug_allows_all);
    RUN_TEST(test_nrf_match_drops_whole_control_range);
    RUN_TEST(test_nrf_match_allows_only_ping);
    return UNITY_END();
}
