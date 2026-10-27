/**
 * @file test_cli.c
 * @brief cli_dispatch() 的电脑端单元测试（seam A，2026-10-25 与用户确认）。
 *
 * 处理函数由测试提供，只记录自己收到的 argc/argv，用来观察 cli_dispatch 的行为。
 * 期望值都是手写的字面量，来自 cli.h 里约定的规则。
 */
#include "unity.h"
#include "cli.h"

#include <string.h>

/** 假处理函数收到的调用记录 */
typedef struct
{
    int calls;                   /**< 被调用次数 */
    int argc;                    /**< 最近一次的 argc */
    char argv[CLI_MAX_ARGS][32]; /**< 最近一次的 argv 拷贝（原 argv 指向行缓冲区） */
    cli_result_t ret;            /**< 要返回给 cli_dispatch 的值 */
} spy_t;

static spy_t spy_led;
static spy_t spy_help;
static spy_t spy_set;

/**
 * @brief 把一次调用记录进 spy。
 * @param s    记录表
 * @param argc 参数个数
 * @param argv 参数
 * @return s->ret，即测试预先设定的处理结果
 */
static cli_result_t spy_record(spy_t *s, int argc, char *argv[])
{
    s->calls++;
    s->argc = argc;
    // 拷贝而不是存指针：argv 指向测试里的行缓冲区，后续断言前它可能被复用
    for (int i = 0; i < argc && i < CLI_MAX_ARGS; i++)
    {
        strncpy(s->argv[i], argv[i], sizeof s->argv[i] - 1);
        s->argv[i][sizeof s->argv[i] - 1] = '\0';
    }
    return s->ret;
}

/**
 * @brief led 命令的假处理函数。
 * @param argc 参数个数
 * @param argv 参数
 * @return spy_led.ret
 */
static cli_result_t fake_led(int argc, char *argv[])
{
    return spy_record(&spy_led, argc, argv);
}

/**
 * @brief help 命令的假处理函数。
 * @param argc 参数个数
 * @param argv 参数
 * @return spy_help.ret
 */
static cli_result_t fake_help(int argc, char *argv[])
{
    return spy_record(&spy_help, argc, argv);
}

/**
 * @brief set 命令的假处理函数。
 * @param argc 参数个数
 * @param argv 参数
 * @return spy_set.ret
 */
static cli_result_t fake_set(int argc, char *argv[])
{
    return spy_record(&spy_set, argc, argv);
}

/** 测试用命令表：help 不带参数，led 正好带 2 个参数，set 带 0–7 个参数（凑满 CLI_MAX_ARGS） */
static const cli_cmd_t table[] = {
    {"help", 0, 0, fake_help, "list commands"},
    {"led", 2, 2, fake_led, "led <0|1> <on|off>"},
    {"set", 0, CLI_MAX_ARGS - 1, fake_set, "set <up to 7 values>"},
};
static const size_t table_n = sizeof table / sizeof table[0];

/** @brief Unity 在每个测试前调用：清空所有调用记录，让测试互不影响。 */
void setUp(void)
{
    memset(&spy_led, 0, sizeof spy_led);
    memset(&spy_help, 0, sizeof spy_help);
    memset(&spy_set, 0, sizeof spy_set);
}

/** @brief Unity 在每个测试后调用：本文件没有需要释放的资源。 */
void tearDown(void)
{
}

/** @brief 不带参数的命令：调用对应处理函数，argv[0] 是命令名。 */
static void test_command_without_args_calls_its_handler(void)
{
    char line[] = "help";

    TEST_ASSERT_EQUAL(CLI_OK, cli_dispatch(table, table_n, line));
    TEST_ASSERT_EQUAL_INT(1, spy_help.calls);
    TEST_ASSERT_EQUAL_INT(1, spy_help.argc);
    TEST_ASSERT_EQUAL_STRING("help", spy_help.argv[0]);
    TEST_ASSERT_EQUAL_INT(0, spy_led.calls);
}

/** @brief 带参数的命令：按空格拆开，argv 依次是命令名和各参数。 */
static void test_args_are_split_on_spaces(void)
{
    char line[] = "led 0 on";

    TEST_ASSERT_EQUAL(CLI_OK, cli_dispatch(table, table_n, line));
    TEST_ASSERT_EQUAL_INT(1, spy_led.calls);
    TEST_ASSERT_EQUAL_INT(3, spy_led.argc);
    TEST_ASSERT_EQUAL_STRING("led", spy_led.argv[0]);
    TEST_ASSERT_EQUAL_STRING("0", spy_led.argv[1]);
    TEST_ASSERT_EQUAL_STRING("on", spy_led.argv[2]);
}

/** @brief 首尾空白被忽略，连续的空格和 Tab 只算一个分隔。 */
static void test_extra_spaces_and_tabs_are_ignored(void)
{
    char line[] = "  led\t 1   off \t";

    TEST_ASSERT_EQUAL(CLI_OK, cli_dispatch(table, table_n, line));
    TEST_ASSERT_EQUAL_INT(3, spy_led.argc);
    TEST_ASSERT_EQUAL_STRING("led", spy_led.argv[0]);
    TEST_ASSERT_EQUAL_STRING("1", spy_led.argv[1]);
    TEST_ASSERT_EQUAL_STRING("off", spy_led.argv[2]);
}

/** @brief 空行和只有空白的行：返回 CLI_EMPTY，不调用任何处理函数。 */
static void test_empty_or_blank_line_is_empty(void)
{
    char empty[] = "";
    char blank[] = " \t  ";

    TEST_ASSERT_EQUAL(CLI_EMPTY, cli_dispatch(table, table_n, empty));
    TEST_ASSERT_EQUAL(CLI_EMPTY, cli_dispatch(table, table_n, blank));
    TEST_ASSERT_EQUAL_INT(0, spy_help.calls + spy_led.calls);
}

/** @brief 命令名精确匹配、区分大小写：前缀、多字符、大写都算未知命令，不调用处理函数。 */
static void test_unknown_or_inexact_name_is_unknown(void)
{
    char foo[] = "foo";
    char prefix[] = "le 0 on";
    char longer[] = "helpme";
    char upper[] = "LED 0 on";

    TEST_ASSERT_EQUAL(CLI_ERR_UNKNOWN, cli_dispatch(table, table_n, foo));
    TEST_ASSERT_EQUAL(CLI_ERR_UNKNOWN, cli_dispatch(table, table_n, prefix));
    TEST_ASSERT_EQUAL(CLI_ERR_UNKNOWN, cli_dispatch(table, table_n, longer));
    TEST_ASSERT_EQUAL(CLI_ERR_UNKNOWN, cli_dispatch(table, table_n, upper));
    TEST_ASSERT_EQUAL_INT(0, spy_help.calls + spy_led.calls);
}

/** @brief 参数个数不在 [min_args, max_args] 内：返回 CLI_ERR_ARGC，不调用处理函数。 */
static void test_wrong_arg_count_is_rejected(void)
{
    char too_few[] = "led 0";
    char too_many[] = "led 0 on now";
    char help_with_arg[] = "help led";

    TEST_ASSERT_EQUAL(CLI_ERR_ARGC, cli_dispatch(table, table_n, too_few));
    TEST_ASSERT_EQUAL(CLI_ERR_ARGC, cli_dispatch(table, table_n, too_many));
    TEST_ASSERT_EQUAL(CLI_ERR_ARGC, cli_dispatch(table, table_n, help_with_arg));
    TEST_ASSERT_EQUAL_INT(0, spy_help.calls + spy_led.calls);
}

/** @brief 正好 8 个词（命令名 + 7 个参数）可以执行；第 9 个词起返回 CLI_ERR_TOO_MANY，不调用处理函数。 */
static void test_more_than_max_args_is_rejected(void)
{
    char eight[] = "set 1 2 3 4 5 6 7";
    char nine[] = "set 1 2 3 4 5 6 7 8";

    TEST_ASSERT_EQUAL(CLI_OK, cli_dispatch(table, table_n, eight));
    TEST_ASSERT_EQUAL_INT(8, spy_set.argc);
    TEST_ASSERT_EQUAL_STRING("7", spy_set.argv[7]);

    TEST_ASSERT_EQUAL(CLI_ERR_TOO_MANY, cli_dispatch(table, table_n, nine));
    TEST_ASSERT_EQUAL_INT(1, spy_set.calls);
}

/** @brief 处理函数报告失败时，cli_dispatch 原样返回它的结果。 */
static void test_handler_result_is_returned(void)
{
    char line[] = "led 2 on";
    spy_led.ret = CLI_ERR_HANDLER;

    TEST_ASSERT_EQUAL(CLI_ERR_HANDLER, cli_dispatch(table, table_n, line));
    TEST_ASSERT_EQUAL_INT(1, spy_led.calls);
}

/*
 * cli_dispatch_gated()（比赛模式把关用）：把关函数在命令名和参数个数都合法之后、处理函数之前被调用。
 */

/** 假把关函数的调用记录和预设结果 */
static int gate_calls;
static int gate_last_argc;
static char gate_last_cmd[16];
static bool gate_allow;

/**
 * @brief 假把关函数：记录收到的命令，返回预设结果。
 * @param argc 参数个数
 * @param argv 参数
 * @param ctx  未用
 * @return gate_allow
 */
static bool fake_gate(int argc, char *const argv[], void *ctx)
{
    (void)ctx;
    gate_calls++;
    gate_last_argc = argc;
    strncpy(gate_last_cmd, argv[0], sizeof gate_last_cmd - 1);
    return gate_allow;
}

/** @brief 把关拒绝：返回 CLI_ERR_DENIED，处理函数不被调用。 */
static void test_gate_denies_without_calling_handler(void)
{
    char line[] = "led 1 on";
    gate_calls = 0;
    gate_allow = false;

    TEST_ASSERT_EQUAL(CLI_ERR_DENIED, cli_dispatch_gated(table, table_n, line, fake_gate, NULL));
    TEST_ASSERT_EQUAL_INT(1, gate_calls);
    TEST_ASSERT_EQUAL_INT(3, gate_last_argc);
    TEST_ASSERT_EQUAL_STRING("led", gate_last_cmd);
    TEST_ASSERT_EQUAL_INT(0, spy_led.calls);
}

/** @brief 把关放行：照常调用处理函数并返回它的结果。 */
static void test_gate_allows_and_handler_runs(void)
{
    char line[] = "led 1 on";
    gate_calls = 0;
    gate_allow = true;

    TEST_ASSERT_EQUAL(CLI_OK, cli_dispatch_gated(table, table_n, line, fake_gate, NULL));
    TEST_ASSERT_EQUAL_INT(1, gate_calls);
    TEST_ASSERT_EQUAL_INT(1, spy_led.calls);
}

/** @brief 未知命令、参数个数错、空行：先按原规则报错，不问把关函数（错误提示保持准确）。 */
static void test_gate_not_consulted_for_parse_errors(void)
{
    char unknown[] = "foo";
    char argc_bad[] = "led 1";
    char empty[] = "";
    gate_calls = 0;
    gate_allow = false;

    TEST_ASSERT_EQUAL(CLI_ERR_UNKNOWN, cli_dispatch_gated(table, table_n, unknown, fake_gate, NULL));
    TEST_ASSERT_EQUAL(CLI_ERR_ARGC, cli_dispatch_gated(table, table_n, argc_bad, fake_gate, NULL));
    TEST_ASSERT_EQUAL(CLI_EMPTY, cli_dispatch_gated(table, table_n, empty, fake_gate, NULL));
    TEST_ASSERT_EQUAL_INT(0, gate_calls);
}

/** @brief 把关函数为 NULL 时与 cli_dispatch 相同。 */
static void test_null_gate_behaves_like_dispatch(void)
{
    char line[] = "led 1 on";
    TEST_ASSERT_EQUAL(CLI_OK, cli_dispatch_gated(table, table_n, line, NULL, NULL));
    TEST_ASSERT_EQUAL_INT(1, spy_led.calls);
}

/*
 * cli_parse_hex()：nrf 台架命令的地址和负载输入。
 */

/** @brief 偶数个十六进制数字，大小写都行，按书写顺序成为字节。 */
static void test_parse_hex_accepts_even_digits_any_case(void)
{
    uint8_t out[8] = {0};
    size_t n = 0;
    TEST_ASSERT_TRUE(cli_parse_hex("11aB05", out, sizeof out, &n));
    TEST_ASSERT_EQUAL_size_t(3, n);
    TEST_ASSERT_EQUAL_HEX8(0x11, out[0]);
    TEST_ASSERT_EQUAL_HEX8(0xAB, out[1]);
    TEST_ASSERT_EQUAL_HEX8(0x05, out[2]);
    TEST_ASSERT_TRUE(cli_parse_hex("ff", out, sizeof out, &n));
    TEST_ASSERT_EQUAL_size_t(1, n);
    TEST_ASSERT_EQUAL_HEX8(0xFF, out[0]);
}

/** @brief 奇数位、非十六进制字符、0x 前缀、空串都拒绝，且不改 n。 */
static void test_parse_hex_rejects_malformed(void)
{
    uint8_t out[8];
    size_t n = 99;
    TEST_ASSERT_FALSE(cli_parse_hex("", out, sizeof out, &n));
    TEST_ASSERT_FALSE(cli_parse_hex("123", out, sizeof out, &n));
    TEST_ASSERT_FALSE(cli_parse_hex("0x12", out, sizeof out, &n));
    TEST_ASSERT_FALSE(cli_parse_hex("1g", out, sizeof out, &n));
    TEST_ASSERT_FALSE(cli_parse_hex("12 34", out, sizeof out, &n));
    TEST_ASSERT_EQUAL_size_t(99, n);
}

/** @brief 超过容量拒绝，恰好等于容量接受。 */
static void test_parse_hex_respects_capacity(void)
{
    uint8_t out[2];
    size_t n = 0;
    TEST_ASSERT_TRUE(cli_parse_hex("abcd", out, sizeof out, &n));
    TEST_ASSERT_EQUAL_size_t(2, n);
    TEST_ASSERT_FALSE(cli_parse_hex("abcdef", out, sizeof out, &n));
}

/*
 * cli_parse_i32()（seam E，2026-10-25 与用户确认）：数值参数解析。
 * 例子取台架命令 motor <a|b> <duty> <ms> 的范围：duty −300..300、ms 1..3000。
 */

/** @brief 范围内的正数、负数、带 '+' 号的数都能解析出来。 */
static void test_parse_i32_accepts_in_range_numbers(void)
{
    int32_t v = 0;

    TEST_ASSERT_TRUE(cli_parse_i32("200", -300, 300, &v));
    TEST_ASSERT_EQUAL_INT32(200, v);
    TEST_ASSERT_TRUE(cli_parse_i32("-200", -300, 300, &v));
    TEST_ASSERT_EQUAL_INT32(-200, v);
    TEST_ASSERT_TRUE(cli_parse_i32("+5", -300, 300, &v));
    TEST_ASSERT_EQUAL_INT32(5, v);
}

/** @brief 范围边界含端点：300 和 −300 可以，301 和 −301 拒绝；拒绝时不改写输出。 */
static void test_parse_i32_checks_range_inclusive(void)
{
    int32_t v = 0;

    TEST_ASSERT_TRUE(cli_parse_i32("300", -300, 300, &v));
    TEST_ASSERT_EQUAL_INT32(300, v);
    TEST_ASSERT_TRUE(cli_parse_i32("-300", -300, 300, &v));
    TEST_ASSERT_EQUAL_INT32(-300, v);

    v = 42;
    TEST_ASSERT_FALSE(cli_parse_i32("301", -300, 300, &v));
    TEST_ASSERT_FALSE(cli_parse_i32("-301", -300, 300, &v));
    TEST_ASSERT_FALSE(cli_parse_i32("0", 1, 3000, &v));
    TEST_ASSERT_EQUAL_INT32(42, v);
}

/** @brief 格式不对的一律拒绝：空串、只有符号、尾随字符、小数、十六进制、内部空白。 */
static void test_parse_i32_rejects_malformed(void)
{
    int32_t v = 0;

    TEST_ASSERT_FALSE(cli_parse_i32("", -300, 300, &v));
    TEST_ASSERT_FALSE(cli_parse_i32("-", -300, 300, &v));
    TEST_ASSERT_FALSE(cli_parse_i32("+", -300, 300, &v));
    TEST_ASSERT_FALSE(cli_parse_i32("20x", -300, 300, &v));
    TEST_ASSERT_FALSE(cli_parse_i32("1.5", -300, 300, &v));
    TEST_ASSERT_FALSE(cli_parse_i32("0x10", -300, 300, &v));
    TEST_ASSERT_FALSE(cli_parse_i32(" 5", -300, 300, &v));
    TEST_ASSERT_FALSE(cli_parse_i32("--5", -300, 300, &v));
}

/** @brief 超出 int32 的数字拒绝而不是回绕；int32 两端的值本身能解析。 */
static void test_parse_i32_rejects_overflow(void)
{
    int32_t v = 0;

    TEST_ASSERT_FALSE(cli_parse_i32("2147483648", INT32_MIN, INT32_MAX, &v));
    TEST_ASSERT_FALSE(cli_parse_i32("-2147483649", INT32_MIN, INT32_MAX, &v));
    TEST_ASSERT_FALSE(cli_parse_i32("99999999999999999999", INT32_MIN, INT32_MAX, &v));
    TEST_ASSERT_TRUE(cli_parse_i32("2147483647", INT32_MIN, INT32_MAX, &v));
    TEST_ASSERT_EQUAL_INT32(INT32_MAX, v);
    TEST_ASSERT_TRUE(cli_parse_i32("-2147483648", INT32_MIN, INT32_MAX, &v));
    TEST_ASSERT_EQUAL_INT32(INT32_MIN, v);
}

/**
 * @brief 测试入口：依次运行本文件的全部测试。
 * @return 失败的测试个数，0 表示全部通过（ctest 据此判定）
 */
int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_command_without_args_calls_its_handler);
    RUN_TEST(test_args_are_split_on_spaces);
    RUN_TEST(test_extra_spaces_and_tabs_are_ignored);
    RUN_TEST(test_empty_or_blank_line_is_empty);
    RUN_TEST(test_unknown_or_inexact_name_is_unknown);
    RUN_TEST(test_wrong_arg_count_is_rejected);
    RUN_TEST(test_more_than_max_args_is_rejected);
    RUN_TEST(test_handler_result_is_returned);
    RUN_TEST(test_gate_denies_without_calling_handler);
    RUN_TEST(test_gate_allows_and_handler_runs);
    RUN_TEST(test_gate_not_consulted_for_parse_errors);
    RUN_TEST(test_null_gate_behaves_like_dispatch);
    RUN_TEST(test_parse_hex_accepts_even_digits_any_case);
    RUN_TEST(test_parse_hex_rejects_malformed);
    RUN_TEST(test_parse_hex_respects_capacity);
    RUN_TEST(test_parse_i32_accepts_in_range_numbers);
    RUN_TEST(test_parse_i32_checks_range_inclusive);
    RUN_TEST(test_parse_i32_rejects_malformed);
    RUN_TEST(test_parse_i32_rejects_overflow);
    return UNITY_END();
}
