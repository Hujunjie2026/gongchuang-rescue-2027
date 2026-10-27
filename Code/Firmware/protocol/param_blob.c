/**
 * @file param_blob.c
 * @brief 参数存储格式的实现，接口说明见 param_blob.h。
 */
#include "param_blob.h"

#include "crc16.h"

/** CRC 初值（CRC-16/CCITT-FALSE，同帧层 maix_link） */
#define PARAM_CRC_INIT 0xFFFFu

/**
 * @brief 写小端 u16。
 * @param p 输出位置
 * @param v 值
 */
static void put_u16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
}

/**
 * @brief 写小端 u32。
 * @param p 输出位置
 * @param v 值
 */
static void put_u32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
    p[2] = (uint8_t)(v >> 16);
    p[3] = (uint8_t)(v >> 24);
}

/**
 * @brief 读小端 u16。
 * @param p 输入
 * @return 值
 */
static uint16_t get_u16(const uint8_t *p)
{
    return (uint16_t)(p[0] | (p[1] << 8));
}

/**
 * @brief 读小端 u32。
 * @param p 输入
 * @return 值
 */
static uint32_t get_u32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

size_t param_blob_encode(const param_entry_t *e, size_t n, uint32_t seq, uint8_t *out, size_t cap)
{
    size_t len = PARAM_BLOB_HDR + n * PARAM_BLOB_ENTRY + 2u;
    if (n > PARAM_BLOB_MAX || len > cap)
    {
        return 0u;
    }
    // 头：magic、序号、个数、保留 0
    put_u32(&out[0], PARAM_BLOB_MAGIC);
    put_u32(&out[4], seq);
    put_u16(&out[8], (uint16_t)n);
    put_u16(&out[10], 0u);
    // 参数：id、值（有符号按补码写）
    for (size_t i = 0; i < n; i++)
    {
        uint8_t *p = &out[PARAM_BLOB_HDR + i * PARAM_BLOB_ENTRY];
        put_u16(&p[0], e[i].id);
        put_u32(&p[2], (uint32_t)e[i].value);
    }
    // 尾：CRC 覆盖前面全部字节
    put_u16(&out[len - 2u], crc16_ccitt(PARAM_CRC_INIT, out, len - 2u));
    return len;
}

bool param_blob_decode(const uint8_t *buf, size_t len, param_entry_t *e, size_t *n, uint32_t *seq)
{
    // 先看头：长度够、magic 对、个数不超限（擦除后的 0xFF 在这里就被拒绝）
    if (len < PARAM_BLOB_HDR + 2u || get_u32(&buf[0]) != PARAM_BLOB_MAGIC)
    {
        return false;
    }
    size_t cnt = get_u16(&buf[8]);
    size_t total = PARAM_BLOB_HDR + cnt * PARAM_BLOB_ENTRY + 2u;
    if (cnt > PARAM_BLOB_MAX || total > len)
    {
        return false;
    }
    // 再验 CRC：写到一半掉电的记录在这里被拒绝
    if (crc16_ccitt(PARAM_CRC_INIT, buf, total - 2u) != get_u16(&buf[total - 2u]))
    {
        return false;
    }
    // 取出参数
    for (size_t i = 0; i < cnt; i++)
    {
        const uint8_t *p = &buf[PARAM_BLOB_HDR + i * PARAM_BLOB_ENTRY];
        e[i].id = get_u16(&p[0]);
        e[i].value = (int32_t)get_u32(&p[2]);
    }
    *n = cnt;
    *seq = get_u32(&buf[4]);
    return true;
}

int param_blob_pick(bool a_ok, uint32_t a_seq, bool b_ok, uint32_t b_seq)
{
    // 两份都有效时比序号：有符号差 > 0 说明 B 更新（序号 32 位回绕也对）
    if (a_ok && b_ok)
    {
        return ((int32_t)(b_seq - a_seq) > 0) ? 1 : 0;
    }
    if (a_ok)
    {
        return 0;
    }
    return b_ok ? 1 : -1;
}
