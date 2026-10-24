/**
 * @file test_line_asm.c
 * @brief line_asm_feed() 的电脑端单元测试（seam B，2026-10-25 与用户确认）。
 *
 * 回调由测试提供，把收到的每一行按顺序存下来，用来观察组装结果。
 * 期望值都是手写的字面量，来自 line_asm.h 里约定的规则。
 */
#include "unity.h"
#include "line_asm.h"

#include <string.h>

/** 一个测试里最多收集多少行 */
#define MAX_LINES 8

/** 回调收到的所有行 */
typedef struct
{
    int count;                                /**< 收到的行数 */
    char lines[MAX_LINES][LINE_ASM_MAX_LEN + 1]; /**< 每行的拷贝 */
} sink_t;

static sink_t sink;
static line_asm_t asm_;

/**
 * @brief 测试回调：把一行拷进 sink。
 * @param line 收到的行
 * @param ctx  指向 sink_t
 */
static void collect(char *line, void *ctx)
{
    sink_t *s = ctx;
    // 超过 MAX_LINES 只计数不拷贝，避免测试自己越界
    if (s->count < MAX_LINES)
    {
        strcpy(s->lines[s->count], line);
    }
    s->count++;
}

/**
 * @brief 把一个 C 字符串当作串口收到的字节喂进去。
 * @param text 要喂入的内容，以 '\0' 结尾
 */
static void feed(const char *text)
{
    line_asm_feed(&asm_, (const uint8_t *)text, strlen(text), collect, &sink);
}

/** @brief Unity 在每个测试前调用：清空收集到的行并重置组装器。 */
void setUp(void)
{
    memset(&sink, 0, sizeof sink);
    line_asm_init(&asm_);
}

/** @brief Unity 在每个测试后调用：本文件没有需要释放的资源。 */
void tearDown(void)
{
}

/** @brief 一次送进完整的一行：回调一次，内容不含换行符。 */
static void test_one_complete_line(void)
{
    feed("help\n");

    TEST_ASSERT_EQUAL_INT(1, sink.count);
    TEST_ASSERT_EQUAL_STRING("help", sink.lines[0]);
}

/** @brief \r、\n、\r\n 都算行结束；\r\n 不多出空行；连续空行不回调。 */
static void test_cr_lf_and_crlf_end_a_line_without_empty_lines(void)
{
    feed("ver\r" "uptime\r\n" "help\n" "\r\n\n");

    TEST_ASSERT_EQUAL_INT(3, sink.count);
    TEST_ASSERT_EQUAL_STRING("ver", sink.lines[0]);
    TEST_ASSERT_EQUAL_STRING("uptime", sink.lines[1]);
    TEST_ASSERT_EQUAL_STRING("help", sink.lines[2]);
}

/** @brief 一行分几次送进来：凑齐换行符才回调一次，内容是拼好的整行。 */
static void test_line_split_across_chunks_is_joined(void)
{
    feed("le");
    feed("d 0 o");
    TEST_ASSERT_EQUAL_INT(0, sink.count);

    feed("n\r\n");
    TEST_ASSERT_EQUAL_INT(1, sink.count);
    TEST_ASSERT_EQUAL_STRING("led 0 on", sink.lines[0]);
}

/** @brief 一次送进多行加半行（粘包）：完整的行逐行回调，半行留到下一次。 */
static void test_several_lines_in_one_chunk_are_delivered_in_order(void)
{
    feed("ver\nuptime\nsel");
    TEST_ASSERT_EQUAL_INT(2, sink.count);
    TEST_ASSERT_EQUAL_STRING("ver", sink.lines[0]);
    TEST_ASSERT_EQUAL_STRING("uptime", sink.lines[1]);

    feed("ftest\n");
    TEST_ASSERT_EQUAL_INT(3, sink.count);
    TEST_ASSERT_EQUAL_STRING("selftest", sink.lines[2]);
}

/** @brief 正好 LINE_ASM_MAX_LEN（128）个字符的行照常交付。 */
static void test_line_of_max_len_is_delivered(void)
{
    char text[LINE_ASM_MAX_LEN + 2];
    memset(text, 'a', LINE_ASM_MAX_LEN);
    text[LINE_ASM_MAX_LEN] = '\n';
    text[LINE_ASM_MAX_LEN + 1] = '\0';

    feed(text);

    TEST_ASSERT_EQUAL_INT(1, sink.count);
    TEST_ASSERT_EQUAL_size_t(LINE_ASM_MAX_LEN, strlen(sink.lines[0]));
    TEST_ASSERT_EQUAL_UINT32(0, asm_.overflow_count);
}

/** @brief 129 个字符的行（分两次送入）整行丢弃、计数加 1，它的尾巴不会变成一行垃圾，下一行正常。 */
static void test_overlong_line_is_dropped_and_counted(void)
{
    char head[LINE_ASM_MAX_LEN + 1];
    memset(head, 'b', LINE_ASM_MAX_LEN);
    head[LINE_ASM_MAX_LEN] = '\0';

    feed(head);         // 128 个 'b'，还没超
    feed("bb tail\n");  // 第 129 个字符起超长，这一整行都要丢
    feed("ver\n");

    TEST_ASSERT_EQUAL_INT(1, sink.count);
    TEST_ASSERT_EQUAL_STRING("ver", sink.lines[0]);
    TEST_ASSERT_EQUAL_UINT32(1, asm_.overflow_count);
}

/**
 * @brief 测试入口：依次运行本文件的全部测试。
 * @return 失败的测试个数，0 表示全部通过（ctest 据此判定）
 */
int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_line_of_max_len_is_delivered);
    RUN_TEST(test_overlong_line_is_dropped_and_counted);
    RUN_TEST(test_line_split_across_chunks_is_joined);
    RUN_TEST(test_several_lines_in_one_chunk_are_delivered_in_order);
    RUN_TEST(test_cr_lf_and_crlf_end_a_line_without_empty_lines);
    RUN_TEST(test_one_complete_line);
    return UNITY_END();
}
