/**
 * @file spi1.c
 * @brief SPI1 共享总线的实现，接口说明见 spi1.h。
 *
 * 目前只有自检用的几个字节，用轮询方式收发；以后传输量大（例如读写整页 Flash）时
 * 再按 pinmap.md §3 加上 DMA2 S0/S5（SPI1_RX/TX），接口不变。
 */
#include "spi1.h"

#include "cmsis_os.h"
#include "spi.h"

/** 单次事务的最大长度（字节）：nRF24L01+ 一次最长 1 字节指令 + 32 字节负载（Table 20），取 64 留余量 */
#define SPI1_XFER_MAX 64u

/** HAL 轮询收发的超时（ms）。64 字节在 5.25 Mbit/s 下约 0.1 ms，10 ms 足以判定总线卡死 */
#define SPI1_TIMEOUT_MS 10u

static osMutexId_t spi1_mutex;
static const osMutexAttr_t spi1_mutex_attr = {
    .name = "spi1",
    .attr_bits = osMutexPrioInherit, // 优先级继承，避免低优先级任务持锁时挡住高优先级任务
};

void spi1_init(void)
{
    spi1_mutex = osMutexNew(&spi1_mutex_attr);
}

bool spi1_xfer(const spi1_dev_t *dev, const uint8_t *tx, uint8_t *rx, size_t len)
{
    uint8_t dummy_rx[SPI1_XFER_MAX];

    if (len == 0 || len > SPI1_XFER_MAX)
    {
        return false;
    }
    // HAL_SPI_TransmitReceive 必须有接收缓冲区；调用方不关心接收内容时用栈上的临时缓冲
    uint8_t *rx_buf = (rx != NULL) ? rx : dummy_rx;

    osMutexAcquire(spi1_mutex, osWaitForever);

    // 片选拉低开始事务。nRF24L01+ 要求 CSN 到 SCK 的建立时间 ≥ 2 ns（数据手册 Table 22 Tcc），
    // 从写 GPIO 到 HAL 发出第一个时钟要几十条指令，远大于 2 ns，不需要额外延时
    HAL_GPIO_WritePin(dev->cs_port, dev->cs_pin, GPIO_PIN_RESET);
    HAL_StatusTypeDef st =
        HAL_SPI_TransmitReceive(&hspi1, (uint8_t *)tx, rx_buf, (uint16_t)len, SPI1_TIMEOUT_MS);
    // 片选拉高结束事务。两次事务之间 CSN 至少高 50 ns（Table 22 Tcwh）：
    // 释放锁、下一次拿锁再拉低片选，中间至少几十个时钟周期（168 MHz 下 1 个周期约 6 ns），满足要求
    HAL_GPIO_WritePin(dev->cs_port, dev->cs_pin, GPIO_PIN_SET);

    osMutexRelease(spi1_mutex);

    return st == HAL_OK;
}
