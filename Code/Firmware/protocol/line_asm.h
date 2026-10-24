/**
 * @file line_asm.h
 * @brief 行组装器：把串口零散收到的字节流拼成一行一行，每凑够一行回调一次。
 *
 * 纯 C 模块，不依赖 HAL 和 FreeRTOS，可在电脑上用 Unity 测试（tests/test_line_asm.c）。
 * 串口 DMA + 空闲中断每次交来的数据块长度随机：可能半行，也可能一次好几行，
 * 本模块负责把它们还原成完整的行，交给命令行解析（cli.h）。
 */
#ifndef LINE_ASM_H
#define LINE_ASM_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/** 一行最多多少个字符（不含结尾 '\0'）；最长的命令 "led 0 off" 远小于此，超长的行视为垃圾 */
#define LINE_ASM_MAX_LEN 128

/**
 * @brief 收到完整一行时的回调。
 * @param line 以 '\0' 结尾、不含换行符的一行；指向组装器内部缓冲区，回调返回后失效，
 *             回调里可以原地修改它（cli_dispatch 会这样做）
 * @param ctx  调用 line_asm_feed() 时传入的上下文，原样转交
 */
typedef void (*line_asm_cb_t)(char *line, void *ctx);

/** 组装器状态；调用方分配，用 line_asm_init() 清零后使用，字段只由本模块读写 */
typedef struct
{
    char buf[LINE_ASM_MAX_LEN + 1]; /**< 正在拼的行，+1 留给 '\0' */
    size_t len;                     /**< buf 里已有的字符数 */
    bool discarding;                /**< true：当前行已超长，丢弃直到下一个换行符 */
    uint32_t overflow_count;        /**< 累计丢弃的超长行数，供诊断打印 */
} line_asm_t;

/**
 * @brief 把组装器清回初始状态（丢弃未完成的半行，溢出计数清零）。
 * @param a 组装器，不能为 NULL
 */
void line_asm_init(line_asm_t *a);

/**
 * @brief 喂入一段字节，每凑够一行调用一次 on_line。
 *
 * '\r'、'\n'、"\r\n" 都算行结束；空行（两个换行符之间什么也没有）不回调，
 * 所以 "\r\n" 不会多出一个空行。超过 LINE_ASM_MAX_LEN 的行整行丢弃，overflow_count 加 1。
 *
 * @param a       组装器
 * @param data    收到的字节，可以包含任意多行，也可以只是半行
 * @param len     字节数，可以为 0
 * @param on_line 行回调，不能为 NULL
 * @param ctx     转交给回调的上下文
 *
 * 同一个组装器只能由一个任务使用（不加锁）；不能在中断里调用（回调里会执行命令）。
 */
void line_asm_feed(line_asm_t *a, const uint8_t *data, size_t len, line_asm_cb_t on_line,
                   void *ctx);

#endif /* LINE_ASM_H */
