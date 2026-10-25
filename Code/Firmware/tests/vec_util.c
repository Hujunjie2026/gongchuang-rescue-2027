/**
 * @file vec_util.c
 * @brief 测试辅助函数的实现，接口见 vec_util.h。
 */
#include "vec_util.h"

#include <stdio.h>
#include <string.h>

#include "unity.h"

size_t vec_hex_to_bytes(const char *hex, uint8_t *out, size_t cap)
{
    // 向量文件约定：空数据写成 "-"，避免一行里出现空字段
    if (strcmp(hex, "-") == 0)
    {
        return 0;
    }
    size_t n = strlen(hex) / 2;
    TEST_ASSERT_TRUE_MESSAGE(n <= cap, "vector too long");
    // 每两个十六进制字符是一个字节
    for (size_t i = 0; i < n; i++)
    {
        unsigned v;
        TEST_ASSERT_EQUAL_INT(1, sscanf(&hex[2 * i], "%2x", &v));
        out[i] = (uint8_t)v;
    }
    return n;
}
