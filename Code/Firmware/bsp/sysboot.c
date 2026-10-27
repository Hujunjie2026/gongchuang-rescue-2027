/**
 * @file sysboot.c
 * @brief 启动控制的实现，接口说明与出处见 sysboot.h。
 *
 * .noinit 段：在 STM32F407xx_FLASH.ld 里定义为 NOLOAD，启动代码既不从 Flash 拷贝、也不清零，
 * 所以软件复位前写进去的值复位后仍在。上电时内容是随机的，因此标志用两个互为反码的 32 位字，
 * 随机命中的概率约 2^-64。
 */
#include "sysboot.h"

#include <stdbool.h>
#include <stdint.h>

#include "main.h"

/** 「进入 Bootloader」请求的魔数，任意取一个不容易随机出现的值 */
#define SYSBOOT_MAGIC 0xB007104DUL

/** 系统存储器（内置 Bootloader）起始地址：首字是 Bootloader 的初始栈顶，第二个字是它的复位入口
 *  （参考手册中文版 §2.4 p.56 存储器映射表） */
#define SYSBOOT_SYSMEM_BASE 0x1FFF0000UL

/** 请求标志：魔数和它的反码同时成立才算有请求（.noinit，复位不清零） */
static volatile uint32_t sysboot_req[2] __attribute__((section(".noinit")));
/** 看门狗复位计数：[0] 计数、[1] 它的反码；两者不一致（上电时 RAM 随机）就当 0 */
static volatile uint32_t sysboot_iwdg_cnt[2] __attribute__((section(".noinit")));
/** 卡死任务记录：[0] 任务编号、[1] 反码（不一致 = 没有记录） */
static volatile uint32_t sysboot_wdg_note_raw[2] __attribute__((section(".noinit")));
/** 本次启动时读到的 RCC_CSR（复位标志在 bit 31..25） */
static uint32_t reset_csr;
/** 本次启动时读出的上一轮卡死任务记录；-1 = 没有 */
static int boot_wdg_note = -1;

/**
 * @brief 跳到系统存储器 Bootloader。不返回。
 *
 * 只在复位后、任何初始化之前调用（sysboot_early），此时没有中断、SysTick、PLL 需要关闭。
 * 步骤：打开 SYSCFG 时钟 → 把系统 Flash 映射到 0 地址 → 用 Bootloader 自己的栈顶设置 MSP → 跳到它的复位入口。
 */
static void sysboot_jump_to_bootloader(void) __attribute__((noreturn));
static void sysboot_jump_to_bootloader(void)
{
    // 读取向量表的头两个字：[0] 初始 MSP，[1] 复位处理函数地址（Thumb 地址，最低位为 1）
    uint32_t sp = *(volatile uint32_t *)SYSBOOT_SYSMEM_BASE;
    uint32_t entry = *(volatile uint32_t *)(SYSBOOT_SYSMEM_BASE + 4u);

    // 系统 Flash 映射到 0x0000 0000（MEM_MODE = 01，§8.2.1），与从 BOOT 引脚启动 Bootloader 时的映射一致
    __HAL_RCC_SYSCFG_CLK_ENABLE();
    __HAL_SYSCFG_REMAPMEMORY_SYSTEMFLASH();

    // 切栈和跳转放在同一条内联汇编里：sp、entry 都在寄存器中。若分开写成 __set_MSP() 再函数调用，
    // 低优化级别下编译器可能在切栈之后从（旧）栈上重新读取 entry，读到的就是错误地址
    __asm volatile("msr msp, %0\n\t"
                   "bx  %1\n\t" ::"r"(sp),
                   "r"(entry)
                   : "memory");
    for (;;)
    {
    }
}

/**
 * @brief 读出并清除复位标志，维护看门狗复位计数。
 *
 * 只在 sysboot_early 里调用一次（main 之前没有别的代码读 RCC_CSR）。
 */
static void capture_reset_cause(void)
{
    // 复位标志一直保留到写 RMVF 清除（RM0090 §7.3.21），先读后清，下一次复位才是干净的
    reset_csr = RCC->CSR;
    RCC->CSR |= RCC_CSR_RMVF;

    // 计数有效性：上电（POR/BOR）后 RAM 是随机的，一律从 0 开始；其余复位保留 .noinit 里的值
    uint32_t n = sysboot_iwdg_cnt[0];
    bool valid = (sysboot_iwdg_cnt[1] == ~n) && (reset_csr & (RCC_CSR_PORRSTF | RCC_CSR_BORRSTF)) == 0u;
    if (!valid)
    {
        n = 0u;
    }
    // 独立看门狗复位：计数加 1
    if ((reset_csr & RCC_CSR_IWDGRSTF) != 0u)
    {
        n++;
    }
    sysboot_iwdg_cnt[0] = n;
    sysboot_iwdg_cnt[1] = ~n;

    // 上一轮的卡死任务记录：两个字互为反码才有效（上电时 RAM 随机，命中概率约 2^-32），读出后清除
    uint32_t note = sysboot_wdg_note_raw[0];
    if (sysboot_wdg_note_raw[1] == ~note && note < 0xFFu)
    {
        boot_wdg_note = (int)note;
    }
    sysboot_wdg_note_raw[0] = 0u;
    sysboot_wdg_note_raw[1] = 0u;
}

void sysboot_wdg_note_set(uint32_t task)
{
    sysboot_wdg_note_raw[0] = task;
    sysboot_wdg_note_raw[1] = ~task;
}

int sysboot_wdg_note(void)
{
    return boot_wdg_note;
}

const char *sysboot_reset_cause(void)
{
    // 按优先级取一个：看门狗 > 低功耗 > 上电 / 掉电 > 软件 > 复位键（内部复位都会同时置 PINRSTF）
    if ((reset_csr & RCC_CSR_IWDGRSTF) != 0u)
    {
        return "iwdg";
    }
    if ((reset_csr & RCC_CSR_WWDGRSTF) != 0u)
    {
        return "wwdg";
    }
    if ((reset_csr & RCC_CSR_LPWRRSTF) != 0u)
    {
        return "low-power";
    }
    if ((reset_csr & (RCC_CSR_PORRSTF | RCC_CSR_BORRSTF)) != 0u)
    {
        return "power-on";
    }
    if ((reset_csr & RCC_CSR_SFTRSTF) != 0u)
    {
        return "software";
    }
    return "pin";
}

uint32_t sysboot_iwdg_resets(void)
{
    return sysboot_iwdg_cnt[0];
}

void sysboot_early(void)
{
    // 先记下复位原因：下面两种情况会再复位，复位后这次的原因就看不到了（下一次读到的是 software）
    capture_reset_cause();

    // 情况 1：上一轮软件复位前留下了「进 Bootloader」请求。先清标志再跳，
    // 这样 Bootloader 里再复位（例如 Go 失败后手动复位）时不会又跳回 Bootloader
    if (sysboot_req[0] == SYSBOOT_MAGIC && sysboot_req[1] == ~SYSBOOT_MAGIC)
    {
        sysboot_req[0] = 0u;
        sysboot_req[1] = 0u;
        sysboot_jump_to_bootloader();
    }

    // 情况 2：由 Bootloader 的 Go 命令启动。此时 0 地址仍映射着系统 Flash（MEM_MODE = 01），
    // 时钟和 USART1 等也是 Bootloader 配置过的，HAL 的初始化未必能从这种状态正确接手，
    // 所以直接软件复位，复位后 MEM_MODE 由 BOOT 引脚重新决定（= 00，主 Flash）
    __HAL_RCC_SYSCFG_CLK_ENABLE();
    if ((SYSCFG->MEMRMP & SYSCFG_MEMRMP_MEM_MODE) != 0u)
    {
        NVIC_SystemReset();
    }
}

void sysboot_enter_bootloader(void)
{
    sysboot_req[0] = SYSBOOT_MAGIC;
    sysboot_req[1] = ~SYSBOOT_MAGIC;
    // 保证两个写操作在复位请求之前真正落到 RAM（NVIC_SystemReset 内部也有 DSB，这里显式写出意图）
    __DSB();
    NVIC_SystemReset();
}

void sysboot_reset(void)
{
    NVIC_SystemReset();
}
