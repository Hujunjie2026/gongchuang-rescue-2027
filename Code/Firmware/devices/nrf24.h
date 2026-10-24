/**
 * @file nrf24.h
 * @brief GT-24 无线模块（nRF24L01P + PA + LNA）的寄存器级驱动，目前提供寄存器读写和上电自检。
 *
 * 依据：
 *   - 寄存器与指令：nRF24L01+ Product Specification Rev 1.0（本地 `元器件资料/NRF24L01P+PA+LNA无线模块/
 *     NRF24L01P数据手册.pdf`），§8.3.1 Table 20「Command set」（第 51 页）、§9.1 Table 28「Register map」
 *     （第 57–63 页）。
 *   - 接线：Docs/hardware/pinmap.md §2：SPI1 + CE = PG6、CSN = PG7、IRQ = PG8（EXTI 下降沿）。
 *     **GT-24 引脚编号与板载 J8 插座不同，只能按丝印信号名接线**（AGENTS.md 安全红线）。
 *   - 实测：Docs/tests/measurement-guide.md T9（2026-10-25，自检各项读数与下面的复位值一致）。
 *
 * 安全约定：本驱动全程保持 CE 为低电平。CE 低时芯片只能处于掉电或待机模式（§6.1.6 Table 15），
 * 不会发射，也不会进入接收模式。
 */
#ifndef NRF24_H
#define NRF24_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/** 寄存器地址：CONFIG（Table 28，地址 0x00） */
#define NRF24_REG_CONFIG 0x00u
/** 寄存器地址：STATUS（Table 28，地址 0x07） */
#define NRF24_REG_STATUS 0x07u
/** 寄存器地址：TX_ADDR（Table 28，地址 0x10），5 字节，低字节先传 */
#define NRF24_REG_TX_ADDR 0x10u

/** CONFIG 复位值 0x08：只有 bit3 EN_CRC = 1，其余位为 0（Table 28，CONFIG 各位的 Reset Value 一列） */
#define NRF24_CONFIG_RESET 0x08u
/** STATUS 复位值 0x0E：RX_P_NO（bit3:1）= 111「RX FIFO 为空」，其余位为 0（Table 28，STATUS 一行） */
#define NRF24_STATUS_RESET 0x0Eu
/** 地址宽度 5 字节：SETUP_AW 复位值 AW = 11（Table 28，地址 0x03） */
#define NRF24_ADDR_LEN 5u
/** TX_ADDR 复位值 0xE7E7E7E7E7 的单个字节（Table 28，地址 0x10） */
#define NRF24_TX_ADDR_RESET_BYTE 0xE7u

/** 上电复位时间 TPOR 最大 100 ms（§5.7 Table 14），上电后至少等这么久才访问 SPI */
#define NRF24_POR_MS 100u

/** 自检的结果和读到的原始数值，供命令行逐项打印 */
typedef struct
{
    bool spi_ok;                              /**< 所有 SPI 事务都成功 */
    uint8_t config;                           /**< 读到的 CONFIG */
    uint8_t status;                           /**< 读到的 STATUS */
    uint8_t tx_addr_pattern[NRF24_ADDR_LEN];  /**< 写入 TX_ADDR 的测试图案 */
    uint8_t tx_addr_readback[NRF24_ADDR_LEN]; /**< 写入测试图案后读回的 TX_ADDR */
    uint8_t tx_addr_restored[NRF24_ADDR_LEN]; /**< 恢复默认值后读回的 TX_ADDR */
    bool config_ok;                           /**< config == NRF24_CONFIG_RESET */
    bool status_ok;                           /**< status == NRF24_STATUS_RESET */
    bool tx_addr_ok;                          /**< 读回与测试图案一致 */
    bool restore_ok;                          /**< 恢复后读回为 E7 E7 E7 E7 E7 */
} nrf24_selftest_t;

/**
 * @brief 把 CE 拉低，保证模块不发射。
 *
 * CubeMX 已把 PG6 初始化为低电平，这里再显式设置一次，不依赖生成代码的配置。
 * 在任何 nRF24 操作之前调用一次；只能在任务里调用。
 */
void nrf24_init(void);

/**
 * @brief 读寄存器（R_REGISTER = 0b000A_AAAA，Table 20）。
 * @param reg 寄存器地址 0x00..0x1F（只用低 5 位）
 * @param buf 输出，len 字节，低字节在前（多字节寄存器如 TX_ADDR）
 * @param len 字节数 1..5
 * @return SPI 成功返回 true
 *
 * 只能在任务里调用，不能在中断里调用；内部经 spi1_xfer() 加锁，可被多个任务调用。
 */
bool nrf24_read_reg(uint8_t reg, uint8_t *buf, size_t len);

/**
 * @brief 写寄存器（W_REGISTER = 0b001A_AAAA，Table 20；只能在掉电或待机模式下执行）。
 * @param reg 寄存器地址 0x00..0x1F（只用低 5 位）
 * @param buf 要写的数据，len 字节，低字节在前
 * @param len 字节数 1..5
 * @return SPI 成功返回 true
 *
 * 调用约束同 nrf24_read_reg()。
 */
bool nrf24_write_reg(uint8_t reg, const uint8_t *buf, size_t len);

/**
 * @brief 上电自检：读 CONFIG、STATUS，对 TX_ADDR 做写入—读回比对，最后恢复 TX_ADDR 默认值。
 * @param r 输出：每一项的读数和是否通过
 * @return 全部通过返回 true
 *
 * 要求：上电后至少 NRF24_POR_MS 才能调用，且之前没有改过 CONFIG/STATUS（否则复位值比对会失败）。
 * 全程 CE 为低，不发射。只能在任务里调用，耗时约 1 ms 以内。
 */
bool nrf24_selftest(nrf24_selftest_t *r);

#endif /* NRF24_H */
