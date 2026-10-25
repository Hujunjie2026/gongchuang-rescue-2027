/**
 * @file crc16.h
 * @brief CRC-16/CCITT-FALSE 校验：MaixCAM2 链路帧（protocol/maix_link）和串口回环测试包（protocol/loop_pkt）共用。
 *
 * 纯 C，不依赖 HAL，可在电脑上测试（tests/test_crc16.c）。
 * 参数（Docs/protocols/maixcam-stm32.md §2）：多项式 0x1021，初值 0xFFFF，输入输出都不反射，结果不异或。
 * 标准校验值：对 ASCII "123456789" 计算得 0x29B1（CRC 参数目录的 check value）。
 * 金标准向量：protocol/vectors/crc16_ccitt_false.txt（C 与 Python 实现共用）。
 */
#ifndef CRC16_H
#define CRC16_H

#include <stddef.h>
#include <stdint.h>

/** CRC-16/CCITT-FALSE 的初值，分段计算时第一段传它 */
#define CRC16_CCITT_INIT 0xFFFFu

/**
 * @brief 计算（或接着计算）一段数据的 CRC-16/CCITT-FALSE。
 * @param crc  初值：整段计算传 CRC16_CCITT_INIT；分段计算时传上一段的返回值
 * @param data 数据，len 为 0 时可以为 NULL
 * @param len  字节数
 * @return 新的 CRC 值
 *
 * 逐位计算（不查表）：每字节约 8 次移位，168 MHz 下 1 KB 约 0.1 ms，链路数据量用不着查表省下的时间，
 * 也省掉 512 字节的表。纯函数，可重入，可在中断里调用。
 */
uint16_t crc16_ccitt(uint16_t crc, const uint8_t *data, size_t len);

#endif /* CRC16_H */
