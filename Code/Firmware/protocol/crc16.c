/**
 * @file crc16.c
 * @brief CRC-16/CCITT-FALSE 的实现，参数与出处见 crc16.h，行为规格见 tests/test_crc16.c。
 *
 * 原理速读：CRC 把数据看成一个很长的二进制多项式，除以生成多项式 x^16 + x^12 + x^5 + 1（0x1021），
 * 余数就是校验值。按位实现时，寄存器 crc 里保存当前余数：每进来一个字节，先把它异或进 crc 的高 8 位，
 * 然后做 8 次「左移一位；若移出的最高位是 1，就再异或 0x1021」，这正是二进制长除法每一步的减法（异或）。
 * 不反射 = 数据从最高位开始处理；初值 0xFFFF 让开头的 0x00 字节也会改变结果。
 *
 * 参考资料：
 *   - Ross N. Williams，A Painless Guide to CRC Error Detection Algorithms（1993），
 *     http://www.ross.net/crc/download/crc_v3.txt —— 按位算法与「参数模型」的通俗讲解
 *   - CRC 参数目录 https://reveng.sourceforge.io/crc-catalogue/16.htm 的 CRC-16/IBM-3740 条目
 *     （别名 CRC-16/CCITT-FALSE：width 16、poly 0x1021、init 0xFFFF、不反射、xorout 0、check 0x29B1）
 */
#include "crc16.h"

/** 生成多项式 x^16 + x^12 + x^5 + 1 去掉最高次项后的低 16 位 */
#define CRC16_CCITT_POLY 0x1021u
/** 16 位寄存器的最高位，用来判断左移时是否「溢出」到 x^16 */
#define CRC16_TOP_BIT 0x8000u

uint16_t crc16_ccitt(uint16_t crc, const uint8_t *data, size_t len)
{
    for (size_t i = 0; i < len; i++)
    {
        // 新字节对齐到余数的高 8 位（不反射：字节最高位对应多项式的最高次）
        crc ^= (uint16_t)((uint16_t)data[i] << 8);
        // 长除法的 8 步：最高位为 1 时这一步「够减」，减法在 GF(2) 里就是异或生成多项式
        for (int bit = 0; bit < 8; bit++)
        {
            if (crc & CRC16_TOP_BIT)
            {
                crc = (uint16_t)((crc << 1) ^ CRC16_CCITT_POLY);
            }
            else
            {
                crc = (uint16_t)(crc << 1);
            }
        }
    }
    return crc;
}
