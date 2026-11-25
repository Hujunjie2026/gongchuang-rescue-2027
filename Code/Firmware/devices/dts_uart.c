/** @file dts_uart.c
 *  @brief DTS6012M 测距协议实现，依据《DTS6012M 用户手册》§9.1。
 */
#include "dts_uart.h"

#include <string.h>

/* §9.1.3.1：短应答和测量帧共用前六字节，包括大端长度的高字节 00。 */
static const uint8_t reply_prefix[] = {0xA5, 0x03, 0x20, 0x01, 0x00, 0x00};
enum { DTS_HEADER_BYTES = 7, DTS_ACK_BYTES = 1, DTS_DATA_BYTES = 14, DTS_CRC_BYTES = 2 };

/* §9.1.3.1：命令 01，无载荷；前七字节的 CRC 为 0x026E，高字节先发。 */
const uint8_t dts_uart_start_frame[9] = {0xA5, 0x03, 0x20, 0x01, 0x00, 0x00, 0x00, 0x02, 0x6E};

/** @brief 按手册 §9.1 计算应答帧校验，纯计算，可重入。
 * @param frame 从帧头起的连续字节。 @param count 校验覆盖长度，短应答 8 字节，测量帧 21 字节。
 * @return CRC-16/MODBUS 的 16 位数值，尚未拆分线路字节。
 */
static uint16_t reply_crc(const uint8_t *frame, size_t count)
{
    uint16_t crc = 0xFFFFu; /* §9.1 规定的初值。 */
    for (size_t i = 0; i < count; ++i)
    {
        crc ^= frame[i]; /* 输入反射，每字节从寄存器低位进入。 */
        for (unsigned bit = 0; bit < 8u; ++bit)
        {
            /* 低位移出为 1 时，用 0x8005 的反射多项式 0xA001 反馈。 */
            crc = (uint16_t)((crc >> 1) ^ ((crc & 1u) ? 0xA001u : 0u));
        }
    }
    return crc; /* 输出异或值为零。 */
}

/** @brief 消费指定前缀，保留下一候选帧头及后续字节，仅由接收任务调用。
 * @param parser 当前实例。 @param count 已消费字节数，1 至 used。
 */
static void consume_prefix(dts_uart_parser_t *parser, size_t count)
{
    /* 尚未解析的尾部可能已经包含下一帧，跳过帧间噪声后一起保留。 */
    while (count < parser->used && parser->frame[count] != reply_prefix[0])
    {
        ++count;
    }
    parser->used -= (uint8_t)count;
    memmove(parser->frame, parser->frame + count, parser->used);
}

/** @brief 按到达顺序解析主目标距离；参数、返回值及调用约束见 dts_uart.h。 */
bool dts_uart_feed(dts_uart_parser_t *parser, uint8_t byte, uint16_t *mm)
{
    /* 帧间噪声直接跳过；候选帧头逐字节核对，避免误把其他应答当作测距。 */
    if (parser->used == 0u && byte != reply_prefix[0])
    {
        return false;
    }
    parser->frame[parser->used++] = byte;
    /* 损坏的长帧内可能已有完整短应答；处理完已缓存字节后再等待新输入。 */
    while (parser->used > 0u)
    {
        const size_t prefix = parser->used < sizeof reply_prefix ? parser->used : sizeof reply_prefix;
        if (memcmp(parser->frame, reply_prefix, prefix) != 0)
        {
            ++parser->errors;
            consume_prefix(parser, 1);
            continue;
        }
        if (parser->used < DTS_HEADER_BYTES)
        {
            return false;
        }

        /* 大端长度高字节已核对为零；低字节区分开流短应答和测量帧。 */
        const uint8_t length = parser->frame[DTS_HEADER_BYTES - 1];
        if (length != DTS_ACK_BYTES && length != DTS_DATA_BYTES)
        {
            ++parser->errors;
            consume_prefix(parser, 1);
            continue;
        }
        const size_t crc_offset = DTS_HEADER_BYTES + length;
        const size_t total = crc_offset + DTS_CRC_BYTES;
        if (parser->used < total)
        {
            return false;
        }

        /* §9.1.2：两种应答都用大端 CRC，覆盖帧头至载荷末尾。 */
        const uint16_t received = (uint16_t)(((uint16_t)parser->frame[crc_offset] << 8) |
                                             parser->frame[crc_offset + 1]);
        if (reply_crc(parser->frame, crc_offset) != received)
        {
            ++parser->errors;
            consume_prefix(parser, 1);
            continue;
        }
        if (length == DTS_ACK_BYTES)
        {
            /* 短应答没有距离，消费整帧并继续检查已缓存的后续字节。 */
            consume_prefix(parser, total);
            continue;
        }

        /* 测量帧占满整个缓冲区；即使越界，完整测量帧仍证明设备在开流。 */
        parser->used = 0;
        ++parser->frames;
        /* §9.1.3.1：帧偏移 13、14 是主目标距离，低字节在前。 */
        const uint16_t distance_mm = (uint16_t)(parser->frame[13] | ((uint16_t)parser->frame[14] << 8));
        /* §2 规定有效量程为 0.2 至 20 m。 */
        if (distance_mm < 200u || distance_mm > 20000u)
        {
            return false;
        }
        *mm = distance_mm;
        return true;
    }
    return false;
}
