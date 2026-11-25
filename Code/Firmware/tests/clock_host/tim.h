/** @file tim.h @brief 仅替换 TIM2 寄存器读数，主机链接真实 bsp/time_us.c 的回绕扩展。 */
#pragma once
#include <stdint.h>
uint32_t clock_host_counter(void);
#define __HAL_TIM_GET_COUNTER(timer) clock_host_counter()
#define HAL_TIM_Base_Start(timer) ((void)0)

/* 用可观察的屏蔽状态验证 time_us64 在 TIM6 和已关中断的调用点可嵌套。 */
extern uint32_t clock_host_primask;
#define __get_PRIMASK() (clock_host_primask)
#define __disable_irq() (clock_host_primask = 1u)
#define __set_PRIMASK(previous) (clock_host_primask = (previous))
