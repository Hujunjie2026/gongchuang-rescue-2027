/** @file stm32f4xx.h @brief 软复位测试的 PWR/RCC/RTC 寄存器替身，仅保留 BKP16..19。 */
#pragma once
#include "main.h"
typedef struct { volatile uint32_t APB1ENR, BDCR; } host_rcc_t;
typedef struct { volatile uint32_t CR; } host_pwr_t;
typedef struct { volatile uint32_t BKP16R, BKP17R, BKP18R, BKP19R; } host_rtc_t;
extern host_rcc_t host_rcc;
extern host_pwr_t host_pwr;
extern host_rtc_t host_rtc;
#define RCC (&host_rcc)
#define PWR (&host_pwr)
#define RTC (&host_rtc)
#define RCC_APB1ENR_PWREN (1u << 28)
#define RCC_BDCR_RTCSEL (3u << 8)
#define RCC_BDCR_RTCSEL_1 (2u << 8)
#define RCC_BDCR_RTCEN (1u << 15)
#define PWR_CR_DBP (1u << 8)
#define __DSB() ((void)0) /* 单线程主机测试，寄存器写同步可见。 */
