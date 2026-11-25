/** @file stm32f4xx.h @brief RM0090 §6、§23 校时测试的寄存器替身；模拟 RTC 标志和 VBAT 保持。 */
#pragma once
#include <stdint.h>
typedef struct { uint32_t APB1ENR, BDCR; } clock_host_rcc_t;
typedef struct { uint32_t CR; } clock_host_pwr_t;
typedef struct { volatile uint32_t CR, ISR, PRER, TR, DR, SSR, WPR, BKP0R, BKP1R, BKP2R; } clock_host_rtc_t;
extern clock_host_rcc_t clock_rcc;
extern clock_host_pwr_t clock_pwr;
extern clock_host_rtc_t clock_rtc;
#define RCC (&clock_rcc)
#define PWR (&clock_pwr)
#define RTC (&clock_rtc)
#define RCC_APB1ENR_PWREN (1u << 28)
#define PWR_CR_DBP (1u << 8)
#define RCC_BDCR_RTCSEL (3u << 8)
#define RCC_BDCR_RTCSEL_Pos 8u
#define RCC_BDCR_RTCSEL_0 (1u << 8)
#define RCC_BDCR_RTCEN (1u << 15)
#define RCC_BDCR_LSERDY (1u << 1)
#define RCC_BDCR_LSEBYP (1u << 2)
#define RCC_BDCR_LSEON 1u
#define RTC_ISR_INIT (1u << 7)
#define RTC_ISR_INITF (1u << 6)
#define RTC_ISR_RSF (1u << 5)
#define RTC_CR_FMT (1u << 6)
#define RTC_CR_BYPSHAD (1u << 5)
