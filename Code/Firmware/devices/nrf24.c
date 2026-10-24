/**
 * @file nrf24.c
 * @brief GT-24（nRF24L01P）寄存器级驱动的实现，接口说明和资料出处见 nrf24.h。
 *
 * SPI 帧格式（nRF24L01+ 数据手册 Rev 1.0 §8.3.1）：
 *   CSN 拉低 → 先发 1 字节指令（MSB 先），同时 MISO 移出 STATUS → 再收/发数据字节（低字节先）→ CSN 拉高。
 */
#include "nrf24.h"

#include <string.h>

#include "spi1.h"

/** R_REGISTER 指令 = 000A AAAA（Table 20），高 3 位为 000，低 5 位是寄存器地址 */
#define NRF24_CMD_R_REGISTER 0x00u
/** W_REGISTER 指令 = 001A AAAA（Table 20），高 3 位为 001，低 5 位是寄存器地址 */
#define NRF24_CMD_W_REGISTER 0x20u
/** 寄存器地址只占指令的低 5 位（Table 20 中的 AAAAA） */
#define NRF24_REG_ADDR_MASK 0x1Fu
/** 单个寄存器最长 5 字节（Table 20：R_REGISTER/W_REGISTER 的 "# Data bytes" 为 1 to 5） */
#define NRF24_REG_MAX_LEN 5u
/** NOP 指令码（Table 20）；读寄存器时用它填充数据阶段的 MOSI，芯片忽略这些字节 */
#define NRF24_CMD_NOP 0xFFu

/** GT-24 的片选：CSN = PG7，低电平选中（main.h 中由 CubeMX 生成的引脚宏） */
static const spi1_dev_t nrf24_dev = {NRF_CSN_GPIO_Port, NRF_CSN_Pin};

/** TX_ADDR 写入—读回测试用的图案：5 个字节互不相同、各位 0/1 都出现过，
 *  能发现 MOSI/MISO 某根线短路、断路或字节顺序错位 */
static const uint8_t tx_addr_pattern[NRF24_ADDR_LEN] = {0xA5, 0x5A, 0xC3, 0x3C, 0x96};

/**
 * @brief 发一条「指令 + 数据」的寄存器访问帧。
 * @param cmd     指令字节（R_REGISTER 或 W_REGISTER，已含地址）
 * @param tx_data 数据阶段要发的 len 字节；为 NULL 时发 NOP 填充（读操作）
 * @param rx_data 数据阶段收到的 len 字节；为 NULL 时丢弃（写操作）
 * @param len     数据字节数 1..5
 * @return SPI 成功返回 true
 *
 * 发指令字节时芯片同时移出的 STATUS（rx[0]）目前没有用到，直接丢弃。只能在任务里调用。
 */
static bool reg_access(uint8_t cmd, const uint8_t *tx_data, uint8_t *rx_data, size_t len)
{
    uint8_t tx[1 + NRF24_REG_MAX_LEN];
    uint8_t rx[1 + NRF24_REG_MAX_LEN];

    if (len == 0 || len > NRF24_REG_MAX_LEN)
    {
        return false;
    }
    // 组帧：第 1 字节是指令，后面 len 字节是数据（写）或 NOP 填充（读）
    tx[0] = cmd;
    if (tx_data != NULL)
    {
        memcpy(&tx[1], tx_data, len);
    }
    else
    {
        memset(&tx[1], NRF24_CMD_NOP, len);
    }

    if (!spi1_xfer(&nrf24_dev, tx, rx, 1 + len))
    {
        return false;
    }
    // rx[1..len] 是寄存器内容，低字节先到；rx[0] 是 STATUS，丢弃
    if (rx_data != NULL)
    {
        memcpy(rx_data, &rx[1], len);
    }
    return true;
}

void nrf24_init(void)
{
    // CE 低：不进入 TX/RX 模式，不发射（Table 15）
    HAL_GPIO_WritePin(NRF_CE_GPIO_Port, NRF_CE_Pin, GPIO_PIN_RESET);
}

bool nrf24_read_reg(uint8_t reg, uint8_t *buf, size_t len)
{
    // 指令字节 = R_REGISTER | 地址
    return reg_access((uint8_t)(NRF24_CMD_R_REGISTER | (reg & NRF24_REG_ADDR_MASK)), NULL, buf, len);
}

bool nrf24_write_reg(uint8_t reg, const uint8_t *buf, size_t len)
{
    // 指令字节 = W_REGISTER | 地址
    return reg_access((uint8_t)(NRF24_CMD_W_REGISTER | (reg & NRF24_REG_ADDR_MASK)), buf, NULL, len);
}

bool nrf24_selftest(nrf24_selftest_t *r)
{
    static const uint8_t tx_addr_default[NRF24_ADDR_LEN] = {
        NRF24_TX_ADDR_RESET_BYTE, NRF24_TX_ADDR_RESET_BYTE, NRF24_TX_ADDR_RESET_BYTE,
        NRF24_TX_ADDR_RESET_BYTE, NRF24_TX_ADDR_RESET_BYTE};
    bool ok = true;

    memset(r, 0, sizeof *r);
    memcpy(r->tx_addr_pattern, tx_addr_pattern, NRF24_ADDR_LEN);

    // 第 1 步：确认不发射，再读两个只看复位值的寄存器。
    // 模块没接或 MISO 断开时通常读到全 0x00 或全 0xFF，和复位值对不上
    nrf24_init();
    ok &= nrf24_read_reg(NRF24_REG_CONFIG, &r->config, 1);
    ok &= nrf24_read_reg(NRF24_REG_STATUS, &r->status, 1);

    // 第 2 步：TX_ADDR 写入测试图案再读回。复位后芯片处于掉电模式（PWR_UP = 0），
    // 允许执行 W_REGISTER（Table 20：只能在掉电或待机模式下执行）
    ok &= nrf24_write_reg(NRF24_REG_TX_ADDR, tx_addr_pattern, NRF24_ADDR_LEN);
    ok &= nrf24_read_reg(NRF24_REG_TX_ADDR, r->tx_addr_readback, NRF24_ADDR_LEN);

    // 第 3 步：无论比对结果如何都恢复默认值 E7 E7 E7 E7 E7，不给后续的无线配置留下测试残留
    ok &= nrf24_write_reg(NRF24_REG_TX_ADDR, tx_addr_default, NRF24_ADDR_LEN);
    ok &= nrf24_read_reg(NRF24_REG_TX_ADDR, r->tx_addr_restored, NRF24_ADDR_LEN);

    // 第 4 步：逐项判定。SPI 本身失败时各项读数无意义，全部判为失败
    r->spi_ok = ok;
    r->config_ok = ok && r->config == NRF24_CONFIG_RESET;
    r->status_ok = ok && r->status == NRF24_STATUS_RESET;
    r->tx_addr_ok = ok && memcmp(r->tx_addr_readback, tx_addr_pattern, NRF24_ADDR_LEN) == 0;
    r->restore_ok = ok && memcmp(r->tx_addr_restored, tx_addr_default, NRF24_ADDR_LEN) == 0;

    return r->config_ok && r->status_ok && r->tx_addr_ok && r->restore_ok;
}
