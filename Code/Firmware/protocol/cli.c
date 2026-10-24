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
            return table[i].handler(argc, argv);
        }
    }
    return CLI_ERR_UNKNOWN;
}
