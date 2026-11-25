/**
 * @file w25q16.h
 * @brief 板载 SPI Flash W25Q16（2 MB）驱动：JEDEC ID（自检）、读、4 KB 扇区擦除、页编程（参数存储用）。
 *
 * 依据：
 *   - 接线：STM32_F4ZG_Pro核心板--原理图-1712M.pdf，SPI1（PB3/PB4/PB5）+ 片选 F_CS = PB14
 *     （Docs/hardware/pinmap.md §1）。原理图丝印写 W25Q16/W25X16，两种芯片都可能焊上。
 *   - 指令 0x9F 和 ID EF 40 15：实测，Docs/tests/measurement-guide.md T9（2026-10-25 本板读到 EF 40 15）。
 *   - ID EF 30 15（W25X16）：Linux 内核 SPI-NOR 器件表 drivers/mtd/spi-nor/winbond.c 中
 *     "w25x16" 条目 SNOR_ID(0xef, 0x30, 0x15)（https://codebrowser.dev/linux/linux/drivers/mtd/spi-nor/winbond.c.html）。
 *     本板焊的是 W25Q16，这一项只是为了兼容换板；Winbond 原厂手册仍未收录，拿到后补章节号。
 *   - 读写擦指令与时间：Winbond W25Q16JV 数据手册 Rev H（2019-04-08）§9.1 Instruction Set Table 1（p.20）
 *     （06h 写使能、05h 读状态寄存器 1、03h 读数据、02h 页编程、20h 扇区擦除 4 KB），§7.1 状态寄存器
 *     （S0 = BUSY、S1 = WEL），§10.6 AC 特性 p.62（tPP 典型 0.4 ms / 最大 3 ms，tSE 典型 45 ms / 最大 400 ms）。
 *     页 256 字节、页编程不能跨页（Page Program (02h) p.33）。本板芯片的后缀（JV / BV / DV）待核实，这几条指令各代通用。
 */
#ifndef W25Q16_H
#define W25Q16_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/** JEDEC ID 的字节数：厂商 ID、存储器类型、容量 */
#define W25Q16_JEDEC_ID_LEN 3
/** 总容量 2 MB（16 Mbit） */
#define W25Q16_SIZE (2u * 1024u * 1024u)
/** 扇区 4 KB（最小擦除单位） */
#define W25Q16_SECTOR 4096u
/** 页 256 字节（页编程不能跨页） */
#define W25Q16_PAGE 256u

/** @brief 建立 W25 专用优先级继承互斥锁；在内核初始化后、任何使用者任务启动前调用一次。 */
void w25q16_create_lock(void);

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

/**
 * @brief 读数据（指令 03h），任意地址、任意长度。
 * @param addr 起始地址 0..W25Q16_SIZE−1
 * @param buf  输出
 * @param n    字节数，addr + n ≤ W25Q16_SIZE
 * @return SPI 成功返回 true
 *
 * SPI1 单次事务最多 64 字节，内部按 60 字节分段读。只能在任务里调用（SPI1 锁）。
 */
bool w25q16_read(uint32_t addr, uint8_t *buf, size_t n);

/**
 * @brief 擦除一个 4 KB 扇区（指令 20h），等到 BUSY 清零。
 * @param addr 扇区内任意地址（按 4 KB 对齐取扇区）
 * @return 擦完返回 true；SPI 失败或 W25Q16_ERASE_TIMEOUT_MS 内没擦完返回 false
 *
 * 阻塞 45 ms 典型、400 ms 最大（tSE），等待期间用 osDelay 让出 CPU。只能在任务里调用；
 * 调用方若被看门狗监视，要保证时限 > 400 ms。
 */
bool w25q16_erase_sector(uint32_t addr);

/**
 * @brief 写数据（指令 02h，按页和 SPI 事务长度自动分段），每段写完等 BUSY 清零。
 * @param addr 起始地址
 * @param data 数据
 * @param n    字节数，addr + n ≤ W25Q16_SIZE
 * @return 全部写完返回 true
 *
 * 只能把 1 改成 0：目标区域必须先擦除。每段 ≤ 56 字节、0.4–3 ms。只能在任务里调用。
 */
bool w25q16_program(uint32_t addr, const uint8_t *data, size_t n);

#endif /* W25Q16_H */
