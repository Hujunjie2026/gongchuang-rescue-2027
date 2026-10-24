/**
 * @file w25q16.c
 * @brief 板载 SPI Flash W25Q16 驱动的实现，接口说明和资料出处见 w25q16.h。
 */
#include "w25q16.h"

#include "spi1.h"

/** Read JEDEC ID 指令（实测 T9：本板对 0x9F 回出合法 ID；手册章节待核实，见 w25q16.h） */
#define W25Q16_CMD_JEDEC_ID 0x9Fu

/** Winbond 的 JEDEC 厂商 ID（实测 T9） */
#define W25Q16_MFR_WINBOND 0xEFu
/** 存储器类型：W25Q 系列（实测 T9） */
#define W25Q16_TYPE_W25Q 0x40u
/** 存储器类型：W25X 系列（出处：Linux 内核 spi-nor/winbond.c 的 w25x16 条目，见 w25q16.h） */
#define W25Q16_TYPE_W25X 0x30u
/** 容量代码 0x15 = 2^21 字节 = 16 Mbit（实测 T9） */
#define W25Q16_CAP_16MBIT 0x15u

/** W25Q16 的片选：F_CS = PB14，低电平选中（main.h 中由 CubeMX 生成的引脚宏） */
static const spi1_dev_t w25q16_dev = {F_CS_GPIO_Port, F_CS_Pin};

bool w25q16_read_jedec_id(uint8_t id[W25Q16_JEDEC_ID_LEN])
{
    // 一次事务 4 字节：发 0x9F 后再送 3 个空字节，芯片在这 3 个字节期间依次移出 ID
    uint8_t tx[1 + W25Q16_JEDEC_ID_LEN] = {W25Q16_CMD_JEDEC_ID, 0x00, 0x00, 0x00};
    uint8_t rx[1 + W25Q16_JEDEC_ID_LEN];

    if (!spi1_xfer(&w25q16_dev, tx, rx, sizeof tx))
    {
        return false;
    }
    // rx[0] 是发送指令字节时 MISO 上的内容（芯片还没开始输出），丢弃
    id[0] = rx[1]; // 厂商 ID
    id[1] = rx[2]; // 存储器类型
    id[2] = rx[3]; // 容量
    return true;
}

bool w25q16_jedec_id_ok(const uint8_t id[W25Q16_JEDEC_ID_LEN])
{
    // 原理图丝印 W25Q16/W25X16：两种类型码都接受，厂商和容量必须对上
    return id[0] == W25Q16_MFR_WINBOND && (id[1] == W25Q16_TYPE_W25Q || id[1] == W25Q16_TYPE_W25X) &&
           id[2] == W25Q16_CAP_16MBIT;
}
