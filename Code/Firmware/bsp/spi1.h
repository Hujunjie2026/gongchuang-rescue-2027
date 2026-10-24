/**
 * @file spi1.h
 * @brief SPI1 共享总线：W25Q16 和 GT-24（nRF24L01P）共用，互斥锁保护，片选由软件控制。模块前缀 spi1_。
 *
 * 依据：Docs/hardware/pinmap.md §1、§2：SPI1 = PB3 SCK / PB4 MISO / PB5 MOSI；
 * W25Q16 片选 F_CS = PB14，GT-24 片选 NRF_CSN = PG7。
 * 总线参数（spi.c，CubeMX 生成）：模式 0（CPOL = 0，CPHA = 第 1 个边沿），MSB 先发，8 位，
 * 84 MHz / 16 = 5.25 Mbit/s，低于 nRF24L01+ 的上限 10 Mbit/s（nRF24L01+ 数据手册 Rev 1.0 §8.2）。
 */
#ifndef SPI1_H
#define SPI1_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "main.h"

/** SPI1 上的一个从设备：只需要记住它的片选引脚（低电平选中） */
typedef struct
{
    GPIO_TypeDef *cs_port; /**< 片选所在 GPIO 端口，例如 F_CS_GPIO_Port */
    uint16_t cs_pin;       /**< 片选引脚掩码，例如 F_CS_Pin */
} spi1_dev_t;

/**
 * @brief 创建 SPI1 总线互斥锁。
 *
 * 在 osKernelInitialize() 之后、第一次 spi1_xfer() 之前调用一次（app_start() 里）。
 * 片选引脚的初始高电平由 CubeMX 在 MX_GPIO_Init() 里设置，这里不重复设置。
 */
void spi1_init(void);

/**
 * @brief 完成一次完整的 SPI 事务：拿锁 → 拉低片选 → 收发 len 字节 → 拉高片选 → 放锁。
 * @param dev 目标从设备
 * @param tx  要发送的字节，len 个；tx[0] 通常是指令字节
 * @param rx  接收缓冲区，len 个，与发送逐字节对应（rx[i] 是发送 tx[i] 时移进来的字节）；可以为 NULL
 * @param len 字节数，1..64
 * @return 成功返回 true；长度非法、HAL 收发失败或超时（10 ms）返回 false
 *
 * 一次事务内片选保持低电平，事务之间片选一定回到高电平，
 * 所以两个器件的指令不会交错。阻塞式（轮询收发），只能在任务里调用，不能在中断里调用。
 */
bool spi1_xfer(const spi1_dev_t *dev, const uint8_t *tx, uint8_t *rx, size_t len);

#endif /* SPI1_H */
