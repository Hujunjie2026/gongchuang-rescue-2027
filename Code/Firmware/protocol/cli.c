/**
 * @file cli.c
 * @brief 文本命令行解析：拆分参数、匹配命令、检查参数个数，再调用处理函数。
 *
 * 纯 C，不依赖 HAL；接口说明见 cli.h，行为规格见 tests/test_cli.c。
 */
#include "cli.h"

#include <stdbool.h>
#include <string.h>

/**
 * @brief 判断字符是不是参数分隔符。
 * @param c 任意字符
 * @return 空格或 Tab 返回 true
 *
 * 纯函数，可重入。
 */
static bool is_blank(char c)
{
    return c == ' ' || c == '\t';
}

cli_result_t cli_dispatch(const cli_cmd_t *table, size_t n, char *line)
{
    return cli_dispatch_gated(table, n, line, NULL, NULL);
}

cli_result_t cli_dispatch_gated(const cli_cmd_t *table, size_t n, char *line, cli_gate_t gate,
                                void *ctx)
{
    char *argv[CLI_MAX_ARGS];
    int argc = 0;
    char *p = line;

    // 原地拆分：把分隔符改写成 '\0'，argv 直接指向行缓冲区里每个词的开头，省掉拷贝
    while (*p != '\0')
    {
        // 跳过（并截断）一段连续空白，这样前导、尾随、重复的空白都不会产生空参数
        while (is_blank(*p))
        {
            *p++ = '\0';
        }
        if (*p == '\0')
        {
            break;
        }
        // 先检查再写入，防止 argv 越界；超长的行整体拒绝，不执行半截命令
        if (argc == CLI_MAX_ARGS)
        {
            return CLI_ERR_TOO_MANY;
        }
        argv[argc++] = p;
        // 走到这个词的末尾，下一轮循环从分隔符处继续
        while (*p != '\0' && !is_blank(*p))
        {
            p++;
        }
    }
    if (argc == 0)
    {
        return CLI_EMPTY;
    }

    // 在命令表里精确匹配命令名；命令只有几个，线性查找足够
    for (size_t i = 0; i < n; i++)
    {
        if (strcmp(table[i].name, argv[0]) == 0)
        {
            // 参数个数不含命令名本身，超出范围时不调用处理函数，处理函数里就不用再判断个数
            if (argc - 1 < table[i].min_args || argc - 1 > table[i].max_args)
            {
                return CLI_ERR_ARGC;
            }
            // 解析全部合法之后才把关：拒绝的提示只针对「能执行但现在不让执行」的命令
            if (gate != NULL && !gate(argc, argv, ctx))
            {
                return CLI_ERR_DENIED;
            }
            return table[i].handler(argc, argv);
        }
    }
    return CLI_ERR_UNKNOWN;
}

bool cli_parse_i32(const char *s, int32_t min, int32_t max, int32_t *out)
{
    // 自己逐字符解析而不用 strtol：strtol 会跳过前导空白、遇到非法字符静默停下，
    // 还要配合 errno 判断溢出，用来做输入校验容易漏判
    bool neg = false;
    if (*s == '+' || *s == '-')
    {
        neg = (*s == '-');
        s++;
    }
    // 符号后面至少要有一位数字，"" "-" "+" 都不合法
    if (*s == '\0')
    {
        return false;
    }

    // 用 64 位累加绝对值：超过 int32 能表示的最大绝对值 2^31 就立刻拒绝，所以永远不会溢出
    int64_t mag = 0;
    for (; *s != '\0'; s++)
    {
        if (*s < '0' || *s > '9')
        {
            return false;
        }
        mag = mag * 10 + (*s - '0');
        if (mag > 2147483648LL)
        {
            return false;
        }
    }

    // 范围检查也在 64 位下做，−2^31 和超出 int32 的正数都能正确判定
    int64_t v = neg ? -mag : mag;
    if (v < min || v > max)
    {
        return false;
    }
    *out = (int32_t)v;
    return true;
}

/**
 * @brief 一个十六进制数字的值。
 * @param c 字符
 * @return 0..15；不是十六进制数字返回 −1
 *
 * 纯函数，可重入。
 */
static int hex_val(char c)
{
    if (c >= '0' && c <= '9')
    {
        return c - '0';
    }
    if (c >= 'a' && c <= 'f')
    {
        return c - 'a' + 10;
    }
    if (c >= 'A' && c <= 'F')
    {
        return c - 'A' + 10;
    }
    return -1;
}

bool cli_parse_hex(const char *s, uint8_t *out, size_t cap, size_t *n)
{
    size_t len = strlen(s);
    // 必须是非空、偶数位、且不超过容量（两个字符一个字节）
    if (len == 0 || len % 2u != 0u || len / 2u > cap)
    {
        return false;
    }
    // 每两个字符拼成一个字节：高 4 位在前
    for (size_t i = 0; i < len / 2u; i++)
    {
        int hi = hex_val(s[2u * i]);
        int lo = hex_val(s[2u * i + 1u]);
        if (hi < 0 || lo < 0)
        {
            return false;
        }
        out[i] = (uint8_t)((hi << 4) | lo);
    }
    *n = len / 2u;
    return true;
}
