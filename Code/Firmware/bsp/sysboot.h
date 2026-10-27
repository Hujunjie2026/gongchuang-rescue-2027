/**
 * @file sysboot.h
 * @brief 启动控制：软件复位、软件进入系统存储器 Bootloader（免手动接 BOOT0 烧录）。模块前缀 sysboot_。
 *
 * 依据：
 *   - 系统存储器（内置 Bootloader）地址 0x1FFF 0000–0x1FFF 77FF，经 USART1（PA9/PA10）通信、用 HSI 时钟：
 *     参考手册中文版 §2.4「自举配置」p.55–56（正文同时指向 AN2606；AN2606 的章节号待核实，原件未下载）。
 *   - SYSCFG_MEMRMP.MEM_MODE：00 主 Flash、01 系统 Flash 映射到 0x0000 0000，复位后取 BOOT 引脚的值：
 *     参考手册中文版 §8.2.1 p.194。
 *   - 方案选择（用户 2026-10-25 决定）：以本模块的「reboot boot」为主，DTR/RTS 时序为备用，
 *     见 Code/Firmware/README.md §7 与 Code/Tools/flash.py。
 *
 * 工作方式：sysboot_enter_bootloader() 在 .noinit RAM 里写一个请求标志后软件复位；复位后 main() 的第一句
 * sysboot_early() 在任何外设和 IWDG 初始化之前检查标志，有就清掉并跳到 0x1FFF 0000。此时芯片处于复位态
 * （HSI、无中断、外设未开），正是 Bootloader 期望的状态。
 */
#ifndef SYSBOOT_H
#define SYSBOOT_H

#include <stdint.h>

/**
 * @brief 启动最早期的检查，必须是 main() 的第一条语句（Core/Src/main.c USER CODE BEGIN 1）。
 *
 * 两种情况不会返回：
 *   1. 有「进入 Bootloader」请求：清除请求后跳到系统存储器 Bootloader。
 *   2. 本次是被 Bootloader 的 Go 命令启动的（MEM_MODE ≠ 00，系统 Flash 仍映射在 0 地址，时钟、外设都是
 *      Bootloader 留下的状态）：做一次软件复位，让应用从干净的复位态重新启动。复位时 BOOT0 必须为低
 *      （CH340 的 DTR/RTS 空闲时不会拉高 BOOT0，2026-10-25 实测；若手动接的 BOOT0 线没拔，会再次进入
 *      Bootloader）。待核实：Go 之后 MEM_MODE 是否确实保持 01（第 7 项打印复位原因后确认）。
 * 其余情况立即返回（只读写两三个寄存器和几个 RAM 字）。只能在 main() 开头调用一次。
 * 返回前记下复位原因（sysboot_reset_cause）并更新看门狗复位计数（sysboot_iwdg_resets）。
 */
void sysboot_early(void);

/**
 * @brief 本次复位的原因（sysboot_early 里读 RCC_CSR 后清除标志，RM0090 §7.3.21）。
 * @return 短字符串："iwdg" "wwdg" "low-power" "power-on" "software" "pin"（按这个优先级取一个）
 *
 * 内部复位也会拉低 NRST，所以 PINRSTF 几乎总是和别的标志一起出现，只有别的都没有时才算「pin」（按复位键）。
 * 任意任务可调。
 */
const char *sysboot_reset_cause(void);

/**
 * @brief 上电以来独立看门狗复位的次数（.noinit 里计数，上电 / 掉电复位时清零）。
 * @return 次数
 *
 * 用于浸泡测试（T15）判断看门狗有没有咬过；软件复位、按复位键不清零也不增加。任意任务可调。
 */
uint32_t sysboot_iwdg_resets(void);

/**
 * @brief 记下「是哪个任务卡死导致停止喂狗」（.noinit，看门狗复位后还在）。
 * @param task 任务编号（wdg_task_t，0..254）
 *
 * safety 任务停止喂狗时调用一次。任意任务可调（只写两个 RAM 字）。
 */
void sysboot_wdg_note_set(uint32_t task);

/**
 * @brief 上一轮运行留下的卡死任务记录（启动时读出并清除）。
 * @return 任务编号；没有记录（或上电后 RAM 随机）返回 -1
 *
 * 只有本次复位原因是 "iwdg" 时这个记录才说明问题；其他复位原因下也照样读出，供参考。任意任务可调。
 */
int sysboot_wdg_note(void);

/**
 * @brief 请求进入系统存储器 Bootloader：写标志并软件复位。不返回。
 *
 * 调用前应先让串口把要打印的内容发完（命令行里先 osDelay 几十 ms）。可在任务里调用，不能在中断里调用。
 */
void sysboot_enter_bootloader(void) __attribute__((noreturn));

/**
 * @brief 普通软件复位（不进 Bootloader）。不返回。
 *
 * 同 sysboot_enter_bootloader()，调用前先让串口发完。可在任务里调用。
 */
void sysboot_reset(void) __attribute__((noreturn));

#endif /* SYSBOOT_H */
