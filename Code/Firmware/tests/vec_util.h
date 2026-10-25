/**
 * @file vec_util.h
 * @brief 测试辅助：读金标准向量文件（protocol/vectors 目录下的 .txt）时用的十六进制转换。只在电脑端测试里使用。
 */
#ifndef VEC_UTIL_H
#define VEC_UTIL_H

#include <stddef.h>
#include <stdint.h>

/**
 * @brief 把一个十六进制字符串转成字节。
 * @param hex 只含 0-9、A-F（大小写均可）的字符串，长度为偶数；"-" 表示空数据
 * @param out 输出缓冲区
 * @param cap 输出容量（字节）
 * @return 字节数；格式不对或放不下时用 Unity 断言让当前测试失败
 */
size_t vec_hex_to_bytes(const char *hex, uint8_t *out, size_t cap);

#endif /* VEC_UTIL_H */
