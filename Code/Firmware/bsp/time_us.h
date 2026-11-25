/**
 * @file time_us.h
 * @brief 32 位微秒时间戳（TIM2），全车传感器数据的统一时间基准。模块前缀 time_。
 *
 * 依据：Docs/hardware/pinmap.md §2「32 位微秒时间戳 TIM2」；
 * Code/Firmware/README.md §1.2：TIM2 Prescaler = 83，Counter Period = 0xFFFFFFFF，
 * 定时器时钟 84 MHz（APB1 42 MHz ×2，§1.3），84 MHz ÷ (83+1) = 1 MHz，即每 1 µs 加 1。
 */
#ifndef TIME_US_H
#define TIME_US_H

#include <stdint.h>

/**
 * @brief 启动 TIM2 计数。
 *
 * 必须在 MX_TIM2_Init() 之后、任何 time_us() 调用之前执行一次（main.c USER CODE 2）。
 * 不能在中断里调用。
 */
void time_init(void);

/**
 * @brief 读当前微秒时间戳。
 * @return 上电（time_init）以来的微秒数，单位 µs；约 71.6 分钟（2^32 µs）回绕一次，
 *         求时间差时直接无符号相减即可跨回绕
 *
 * 只读一个硬件寄存器，可在任意任务和中断里调用，可重入，耗时约几十 ns。
 */
uint32_t time_us(void);

/**
 * @brief 读不回绕的 64 位微秒时间戳（用于 uptime 这类长时间统计）。
 * @return 上电以来的微秒数，单位 µs
 *
 * 靠软件检测 32 位计数器的回绕来累加高 32 位，所以**两次调用间隔不得超过 71 分钟**，
 * 否则会漏掉一次回绕；心跳任务每 500 ms 调用一次来保证这一点。
 * 短临界区保存并恢复 PRIMASK，可在任务或 TIM6 中断调用；只读 TIM2，无 RTC 访问和 RTOS 调用。
 */
uint64_t time_us64(void);

#endif /* TIME_US_H */
