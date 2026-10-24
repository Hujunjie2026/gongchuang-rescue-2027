/**
 * @file line_asm.c
 * @brief 行组装器：把零散的串口字节拼成完整的行。
 *
 * 纯 C，不依赖 HAL；接口说明见 line_asm.h，行为规格见 tests/test_line_asm.c。
 */
#include "line_asm.h"

#include <string.h>

void line_asm_init(line_asm_t *a)
{
    memset(a, 0, sizeof *a);
}

void line_asm_feed(line_asm_t *a, const uint8_t *data, size_t len, line_asm_cb_t on_line,
                   void *ctx)
{
    for (size_t i = 0; i < len; i++)
    {
        char c = (char)data[i];

        // 遇到换行符：结束当前行。\r 和 \n 同样处理，"\r\n" 的第二个字符碰到的是空行，
        // 空行不回调，所以不需要专门记住上一个字符是不是 \r
        if (c == '\n' || c == '\r')
        {
            if (a->discarding)
            {
                a->discarding = false; // 超长行到此结束，从下一个字符起重新开始收
            }
            else if (a->len > 0)
            {
                a->buf[a->len] = '\0';
                on_line(a->buf, ctx);
            }
            a->len = 0;
            continue;
        }

        // 超长行的剩余部分直接丢掉，直到下一个换行符
        if (a->discarding)
        {
            continue;
        }

        // 再放一个字符就超过上限：整行作废并计数，不把截断的半句交给命令行执行
        if (a->len == LINE_ASM_MAX_LEN)
        {
            a->discarding = true;
            a->len = 0;
            a->overflow_count++;
            continue;
        }
        a->buf[a->len++] = c;
    }
}
