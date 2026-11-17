/** @file tim.h
 * @brief 电机驱动在主机侧可观察的 TIM1 寄存器，以及初始化期间的成功返回值（见 T10）。
 */
#ifndef MOTOR_TEST_TIM_H
#define MOTOR_TEST_TIM_H
#include <stdint.h>
typedef struct
{
    volatile uint32_t ARR, CR1, CCR1, CCR2, CCR3, CCR4;
} motor_test_timer_t;
extern motor_test_timer_t motor_test_timer;
#define TIM1 (&motor_test_timer)
#define TIM_CR1_UDIS (1u << 1) // STM32F4 参考手册 §14.4.1，CR1 的更新禁止位。
#define HAL_OK 0
#define HAL_TIM_PWM_Start(timer, channel) HAL_OK
#endif
