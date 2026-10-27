/**
 * @file param_blob.h
 * @brief 参数在 Flash 里的存储格式（纯逻辑）：一份参数表编码成带序号和 CRC 的记录，两个扇区轮流写。模块前缀 param_blob_。
 *
 * 为什么轮流写两个扇区：Flash 改写要先整扇区擦除（W25Q16JV 4 KB 扇区，擦除 45 ms 典型 / 400 ms 最大，
 * 数据手册 Rev H p.62 tSE）。只用一个扇区时，擦完还没写完就掉电，参数就全丢了。轮流写时旧记录一直在另一个扇区，
 * 启动时取两边「合法且序号更新」的那份，掉电最多丢掉最后一次保存。
 *
 * 记录格式（小端）：
 *   u32 magic = PARAM_BLOB_MAGIC | u32 seq（每保存一次加 1）| u16 count | u16 0 |
 *   count × { u16 id | i32 value } | u16 crc16（CRC-16/CCITT-FALSE，覆盖前面全部字节，protocol/crc16.h）
 * 擦除后的 Flash 全是 0xFF，magic 对不上，自然判为无效。
 * 不依赖 HAL，电脑端有测试（tests/test_param_blob.c）。
 */
#ifndef PARAM_BLOB_H
#define PARAM_BLOB_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/** 记录头的魔数："PRM1" 的 ASCII 小端 */
#define PARAM_BLOB_MAGIC 0x314D5250u
/** 一份记录最多的参数个数 */
#define PARAM_BLOB_MAX 32u
/** 记录头字节数：magic 4 + seq 4 + count 2 + 保留 2 */
#define PARAM_BLOB_HDR 12u
/** 每个参数字节数：id 2 + value 4 */
#define PARAM_BLOB_ENTRY 6u
/** 记录最大字节数：12 + 32 × 6 + 2 = 206 */
#define PARAM_BLOB_MAX_LEN (PARAM_BLOB_HDR + PARAM_BLOB_MAX * PARAM_BLOB_ENTRY + 2u)

/** 一个参数 */
typedef struct
{
    uint16_t id;   /**< 参数编号（nrf-link.md §4） */
    int32_t value; /**< 值（单位见参数表） */
} param_entry_t;

/**
 * @brief 编码一份记录。
 * @param e   参数数组
 * @param n   个数 0..PARAM_BLOB_MAX
 * @param seq 序号
 * @param out 输出缓冲
 * @param cap 容量
 * @return 记录字节数；n 超限或 cap 不够返回 0
 */
size_t param_blob_encode(const param_entry_t *e, size_t n, uint32_t seq, uint8_t *out, size_t cap);

/**
 * @brief 解码并校验一份记录。
 * @param buf 从 Flash 读出的字节（从记录开头起）
 * @param len 字节数（可以比记录长，多余部分忽略）
 * @param e   输出参数数组，容量 PARAM_BLOB_MAX
 * @param n   输出个数
 * @param seq 输出序号
 * @return magic、个数、CRC 都对返回 true；否则 false（输出内容无意义）
 */
bool param_blob_decode(const uint8_t *buf, size_t len, param_entry_t *e, size_t *n, uint32_t *seq);

/**
 * @brief 两个扇区里选哪份：都有效取序号更新的（按有符号差，回绕也对），只有一份有效取它。
 * @param a_ok  扇区 A 有效
 * @param a_seq 扇区 A 的序号
 * @param b_ok  扇区 B 有效
 * @param b_seq 扇区 B 的序号
 * @return 0 = A，1 = B，-1 = 都无效
 *
 * 保存时写到「没被选中」的那个扇区（都无效时写 A）。
 */
int param_blob_pick(bool a_ok, uint32_t a_seq, bool b_ok, uint32_t b_seq);

#endif /* PARAM_BLOB_H */
