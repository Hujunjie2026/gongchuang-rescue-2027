/**
 * @file cli.h
 * @brief 文本命令行解析：把一行文字拆成参数，在命令表里查找命令并调用其处理函数。
 *
 * 纯 C 模块，不依赖 HAL 和 FreeRTOS，可在电脑上用 Unity 测试（tests/test_cli.c）。
 * 需求来源：Code/Firmware/README.md §8「上电自检固件 v0」的命令表。
 *
 * 用法：调用方准备一张 cli_cmd_t 命令表，收到一整行后调用 cli_dispatch()。
 * 行的切分（\r、\n）不在本模块，见 line_asm.h。
 */
#ifndef CLI_H
#define CLI_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/** 一行最多拆出的词数（含命令名本身），也是内部 argv 数组的长度：数组定长，上限必须有；
 *  现有命令最多 3 个词，取 8 让手误多敲几个空格分隔的词时也能给出明确的「参数太多」提示 */
#define CLI_MAX_ARGS 8

/** cli_dispatch() 的返回值；处理函数自己返回 CLI_OK 或 CLI_ERR_HANDLER */
typedef enum
{
    CLI_OK = 0,       /**< 命令执行成功 */
    CLI_EMPTY,        /**< 空行或全是空白，什么也不做 */
    CLI_ERR_UNKNOWN,  /**< 命令表里没有这个命令名 */
    CLI_ERR_ARGC,     /**< 参数个数不在该命令允许的范围内，处理函数未被调用 */
    CLI_ERR_TOO_MANY, /**< 拆出的参数超过 CLI_MAX_ARGS 个，处理函数未被调用 */
    CLI_ERR_HANDLER,  /**< 处理函数自己报告失败（例如参数取值非法） */
    CLI_ERR_DENIED,   /**< 把关函数拒绝（比赛模式下的控制类命令），处理函数未被调用 */
} cli_result_t;

/**
 * @brief 把关函数：决定一条已经通过解析的命令能不能执行（比赛模式锁用，见 safety/match_lock.h）。
 * @param argc 参数个数，含命令名
 * @param argv 参数数组，argv[0] 是命令名
 * @param ctx  调用方传给 cli_dispatch_gated 的上下文
 * @return 允许执行返回 true
 */
typedef bool (*cli_gate_t)(int argc, char *const argv[], void *ctx);

/**
 * @brief 命令处理函数。
 * @param argc 参数个数，含命令名，取值 1..CLI_MAX_ARGS
 * @param argv 参数数组，argv[0] 是命令名；指向调用方传入的行缓冲区内部，只在本次调用内有效
 * @return CLI_OK 或 CLI_ERR_HANDLER
 */
typedef cli_result_t (*cli_handler_t)(int argc, char *argv[]);

/** 命令表的一项 */
typedef struct
{
    const char *name;      /**< 命令名，精确匹配、区分大小写 */
    int min_args;          /**< 命令名之后至少几个参数 */
    int max_args;          /**< 命令名之后最多几个参数 */
    cli_handler_t handler; /**< 处理函数，不能为 NULL */
    const char *help;      /**< 一行说明，给 help 命令打印 */
} cli_cmd_t;

/**
 * @brief 解析一行文字并执行对应命令。
 *
 * 用空格或 Tab 分隔参数，连续空白视为一个分隔，忽略行首和行尾的空白。
 * 不支持引号和转义（本项目的命令都用不到）。
 *
 * @param table 命令表，n 项
 * @param n     命令表项数
 * @param line  以 '\0' 结尾的一行文字，不含换行符；**会被原地修改**（分隔符改写为 '\0'）
 * @return 见 cli_result_t；匹配成功时返回处理函数的返回值
 *
 * 可重入（不使用全局状态）；不能在中断里调用（处理函数一般会打印日志）。
 */
cli_result_t cli_dispatch(const cli_cmd_t *table, size_t n, char *line);

/**
 * @brief 同 cli_dispatch()，但在调用处理函数之前先问把关函数。
 * @param table 命令表，n 项
 * @param n     命令表项数
 * @param line  一行文字，会被原地修改（同 cli_dispatch）
 * @param gate  把关函数；为 NULL 时不把关
 * @param ctx   原样传给 gate
 * @return 把关拒绝时返回 CLI_ERR_DENIED；其余同 cli_dispatch()
 *
 * 只有命令名存在、参数个数合法的命令才会去问 gate；空行、未知命令、参数个数错照常返回各自的错误。
 * 可重入（不使用全局状态）；不能在中断里调用。
 */
cli_result_t cli_dispatch_gated(const cli_cmd_t *table, size_t n, char *line, cli_gate_t gate,
                                void *ctx);

/**
 * @brief 把一个参数解析成十进制整数，并检查取值范围（处理函数里解析数值参数用）。
 *
 * 整个字符串必须是一个十进制整数：可带一个前导 '+' 或 '-'，不允许空串、空白、小数点、
 * 十六进制前缀和尾随字符。拒绝而不是钳位，因为手误敲错的数值（例如电机占空比）不应该被猜测执行。
 *
 * @param s   以 '\0' 结尾的参数字符串（通常是 argv[i]），不能为 NULL
 * @param min 允许的最小值（含）
 * @param max 允许的最大值（含），≥ min
 * @param out 解析成功时写入结果；失败时不修改
 * @return 格式合法且 min ≤ 值 ≤ max 返回 true，否则返回 false（包括超出 int32 范围）
 *
 * 可重入（不使用全局状态），可在任意任务里调用。
 */
bool cli_parse_i32(const char *s, int32_t min, int32_t max, int32_t *out);

/**
 * @brief 把一串十六进制数字解析成字节（例如 "11aB05" → 11 AB 05），台架命令输入地址和负载用。
 *
 * 必须是偶数个 0-9/a-f/A-F 字符，不允许 "0x" 前缀、空白和分隔符；空串不合法。
 *
 * @param s   以 '\0' 结尾的参数字符串，不能为 NULL
 * @param out 输出缓冲区
 * @param cap 输出容量（字节）
 * @param n   成功时写入字节数；失败时不修改
 * @return 格式合法且字节数 1..cap 返回 true（失败时 out 可能已被部分写入）
 *
 * 可重入，可在任意任务里调用。
 */
bool cli_parse_hex(const char *s, uint8_t *out, size_t cap, size_t *n);

#endif /* CLI_H */
