/**
 * @file w25q16.h
 * @brief 板载 SPI Flash W25Q16（2 MB）驱动，目前只提供上电自检用的 JEDEC ID 读取。
 *
 * 依据：
 *   - 接线：STM32_F4ZG_Pro核心板--原理图-1712M.pdf，SPI1（PB3/PB4/PB5）+ 片选 F_CS = PB14
 *     （Docs/hardware/pinmap.md §1）。原理图丝印写 W25Q16/W25X16，两种芯片都可能焊上。
 *   - 指令 0x9F 和 ID EF 40 15：实测，Docs/tests/measurement-guide.md T9（2026-10-25 本板读到 EF 40 15）。
 *   - ID EF 30 15（W25X16）：待核实——本地资料里没有 W25Q16/W25X16 的数据手册
 *     （Docs/datasheets/INDEX.md 未收录），本板也没焊 W25X16，补齐手册后请在此写明章节号。
 */
#ifndef W25Q16_H
#define W25Q16_H

#include <stdbool.h>
#include <stdint.h>

/** JEDEC ID 的字节数：厂商 ID、存储器类型、容量 */
#define W25Q16_JEDEC_ID_LEN 3

/**
 * @brief 读 JEDEC ID（指令 0x9F）。
 * @param id 输出 3 字节：id[0] 厂商（Winbond = 0xEF）、id[1] 类型、id[2] 容量（0x15 = 16 Mbit）
 * @return SPI 收发成功返回 true，否则返回 false（此时 id 内容无意义）
 *
 * 阻塞约十几 µs，只能在任务里调用，不能在中断里调用；与 nRF24 驱动共用 SPI1，内部已加锁。
 */
bool w25q16_read_jedec_id(uint8_t id[W25Q16_JEDEC_ID_LEN]);

/**
 * @brief 判断读到的 JEDEC ID 是不是板载 Flash 的合法 ID。
 * @param id 3 字节 JEDEC ID
 * @return EF 40 15（W25Q16）或 EF 30 15（W25X16）返回 true
 *
 * 纯函数，可在任意上下文调用。
 */
bool w25q16_jedec_id_ok(const uint8_t id[W25Q16_JEDEC_ID_LEN]);

#endif /* W25Q16_H */
