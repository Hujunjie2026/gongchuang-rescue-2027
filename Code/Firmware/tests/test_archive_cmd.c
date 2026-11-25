/** @file test_archive_cmd.c @brief 用真实 CLI、run_store 和双轮卡替身验证有线档案报文。 */
#include "run_archive_cmd.h"
#include "archive_clock.h"
#include "log.h"
#include "tf_archive.h"
#include "unity.h"
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

void sample_host_card(bool inserted, bool locked, unsigned blocks);
static bool active;
static char response[LOG_LINE_MAX];

/** @brief 路线运行状态由测试显式设定。 */
bool route_runner_active(void) { return active; }
/** @brief 同步执行真实维护分派，邮箱调度交错另见 test_route_mailbox.c。 */
bool route_test_maintenance(archive_request_t *req) { run_archive_service(req); return true; }
/** @brief 验证校时路径不经过有线维护门禁；日历本身由时钟模块测试。 */
cli_result_t archive_clock_cmd(int argc, char *argv[])
{
    (void)argc;
    (void)argv;
    log_printf("CLOCK handler");
    return CLI_OK;
}
/** @brief 截取一条完整生产日志供逐字节核对。 */
int log_printf(const char *fmt, ...)
{
    va_list args;
    va_start(args, fmt);
    int n = vsnprintf(response, sizeof response, fmt, args);
    va_end(args);
    return n;
}
/** @brief 输入协议文本并返回应答，不嵌入 CLI 实现的解析规则。 */
static const char *wire(const char *request)
{
    const cli_cmd_t table[] = {{"archive", 2, 7, run_archive_cmd, ""}};
    char line[160];
    snprintf(line, sizeof line, "archive %s", request);
    response[0] = 0;
    cli_dispatch(table, 1, line);
    return response;
}

/** @brief NOR 与 TF 具有同号旧轮，TF 另有较新轮；每次操作均比较线路文本。 */
static void test_select_archive_by_medium_and_id(void)
{
    uint8_t page[248];
    active = false;
    TEST_ASSERT_TRUE(run_store_init());
    TEST_ASSERT_TRUE(run_store_begin(42));
    memset(page, 0xa5, sizeof page);
    TEST_ASSERT_TRUE(run_store_append(page, 64));
    TEST_ASSERT_TRUE(run_store_finish(false));
    // 插入来自另一辆车的同号卡；两种原件可单独读取，开始新轮不会覆盖其一。
    sample_host_card(true, false, 4);
    TEST_ASSERT_TRUE(run_store_refresh());
    TEST_ASSERT_TRUE(tf_archive_begin(42));
    memset(page, 0x31, sizeof page);
    TEST_ASSERT_TRUE(tf_archive_append(page));
    TEST_ASSERT_TRUE(tf_archive_finish(RUN_END_STOP));
    TEST_ASSERT_TRUE(run_store_refresh());
    TEST_ASSERT_TRUE(run_store_begin_samples(43));
    memset(page, 0x32, sizeof page);
    TEST_ASSERT_TRUE(tf_archive_append(page));
    TEST_ASSERT_TRUE(tf_archive_finish(0));
    run_store_tf_closed();

    const char *nor = "0000002a 01 0000000000000040 74465cc5 00 00 0000000000000000"
                      " 0000000000000000 0000000000000000 0000000000000000";
    const char *tf42 = "0000002a 02 00000000000000f8 00000000 10 05 00000000000002bc"
                       " 0000000000000000 123456789abcdef0 0000000000000000";
    const char *tf43 = "0000002b 02 00000000000000f8 00000000 00 05 00000000000002bc"
                       " 0000000000000000 123456789abcdef0 0000000000000000";
    char expected[LOG_LINE_MAX];
    snprintf(expected, sizeof expected, "ARC 00000001 NEXT ffffffff %s\r\n", nor);
    TEST_ASSERT_EQUAL_STRING(expected, wire("next 00000001 00000000"));
    snprintf(expected, sizeof expected, "ARC 00000002 NEXT 00000001 %s\r\n", tf42);
    TEST_ASSERT_EQUAL_STRING(expected, wire("NEXT 00000002 ffffffff"));
    snprintf(expected, sizeof expected, "ARC 00000003 NEXT 00000002 %s\r\n", tf43);
    TEST_ASSERT_EQUAL_STRING(expected, wire("NEXT 00000003 00000001"));
    TEST_ASSERT_EQUAL_STRING("ARC 00000004 END\r\n", wire("NEXT 00000004 00000002"));

    TEST_ASSERT_EQUAL_STRING("ARC 00000005 ERR AMBIGUOUS\r\n", wire("INFO 00000005 0000002a"));
    snprintf(expected, sizeof expected, "ARC 00000006 INFO %s\r\n", tf42);
    TEST_ASSERT_EQUAL_STRING(expected, wire("info 00000006 0000002a 00000002"));
    TEST_ASSERT_EQUAL_STRING("ARC 00000007 EXPORT 0000002a 0000000000000000 3131\r\n",
                             wire("EXPORT 00000007 0000002a 0000000000000000 00000002 00000002"));
    TEST_ASSERT_EQUAL_STRING("ARC 00000007 ERR VERIFY\r\n",
                             wire("COMMIT 00000007 0000002a 00000000000000f8 00000000 00000002 deadbeef"));
    TEST_ASSERT_EQUAL_STRING(expected, wire("INFO 00000006 0000002a 00000002"));
    // FNV-1a 独立金值为 288 个 0x31。显式删除和丢回包重试均不得影响另外两份。
    for (unsigned i = 0; i < 2; ++i)
        TEST_ASSERT_EQUAL_STRING("ARC 00000008 COMMIT 0000002a 00000000000000f8 00000000 00000002\r\n",
                                 wire("COMMIT 00000008 0000002a 00000000000000f8 00000000 00000002 77003aa5"));
    snprintf(expected, sizeof expected, "ARC 00000009 INFO %s\r\n", nor);
    TEST_ASSERT_EQUAL_STRING(expected, wire("INFO 00000009 0000002a"));
    snprintf(expected, sizeof expected, "ARC 0000000a INFO %s\r\n", tf43);
    TEST_ASSERT_EQUAL_STRING(expected, wire("INFO 0000000a 0000002b"));
    // 其他 STATUS 在两次 NEXT 之间发现拔卡时，已发给 PC 的 TF 游标不能吞掉错误。
    sample_host_card(false, false, 0);
    (void)wire("STATUS 0000000b");
    TEST_ASSERT_EQUAL_STRING("ARC 0000000c ERR LIST\r\n", wire("NEXT 0000000c 00000001"));
    TEST_ASSERT_EQUAL_STRING("ARC 0000000d END\r\n", wire("NEXT 0000000d ffffffff"));
}

/** @brief 所有归档操作运行中返回 BUSY，校时独立通过，错误语法不会误触删除。 */
static void test_archive_active_and_parse_errors(void)
{
    active = true;
    const char *queries[] = {"STATUS 00000001", "NEXT 00000001 00000000",
                             "INFO 00000001 00000001", "EXPORT 00000001 00000001 0000000000000000 00000001 00000001",
                             "COMMIT 00000001 00000001 0000000000000001 00000000 00000001 00000000"};
    for (unsigned i = 0; i < sizeof queries / sizeof queries[0]; ++i)
        TEST_ASSERT_EQUAL_STRING("ARC 00000001 ERR BUSY\r\n", wire(queries[i]));
    TEST_ASSERT_EQUAL_STRING("CLOCK handler", wire("CLOCK 00000001 00000000 00000001"));
    active = false;
    TEST_ASSERT_EQUAL_STRING("ARC 00000001 ERR ARGS\r\n", wire("INFO 00000001 00000001 00000000"));
    TEST_ASSERT_EQUAL_STRING("ARC 00000001 ERR ARGS\r\n", wire("NEXT 00000001 1"));
    TEST_ASSERT_EQUAL_STRING("ARC 00000001 ERR ARGS\r\n", wire("COMMIT 00000001 00000001 0000000000000001 00000000"));
}

/** @brief 在带 NOR 掉电替身的 Unity 进程内注册有线协议测试。 */
void run_archive_cmd_tests(void)
{
    RUN_TEST(test_select_archive_by_medium_and_id);
    RUN_TEST(test_archive_active_and_parse_errors);
}
