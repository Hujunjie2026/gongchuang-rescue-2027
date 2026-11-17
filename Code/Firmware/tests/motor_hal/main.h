/** @file main.h
 * @brief 电机驱动的主机测试边界：替代 CMSIS 中断屏蔽寄存器及 HAL 故障入口，见 T10。
 */
#ifndef MOTOR_TEST_MAIN_H
#define MOTOR_TEST_MAIN_H
#include <stdint.h>
#include <stdlib.h>
extern uint32_t motor_test_primask;
#define __get_PRIMASK() (motor_test_primask)
#define __disable_irq() (motor_test_primask = 1u)
#define __set_PRIMASK(previous) (motor_test_primask = (previous))
#define Error_Handler() abort()
#endif
