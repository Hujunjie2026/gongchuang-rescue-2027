/** @file main.h
 * @brief 后侧 I²C 主机测试的 STM32 GPIO 边界，字段对应 RM0090 §8.4。
 */
#ifndef DTS_REAR_TEST_MAIN_H
#define DTS_REAR_TEST_MAIN_H
#include <stdbool.h>
#include <stdint.h>
typedef struct { uint32_t MODER, OTYPER, PUPDR; } GPIO_TypeDef;
typedef enum { GPIO_PIN_RESET, GPIO_PIN_SET } GPIO_PinState;
extern GPIO_TypeDef rear_test_port;
extern bool rear_test_clock;
#define GPIOF (&rear_test_port)
#define GPIO_PIN_3 8u
#define GPIO_PIN_4 16u
#define GPIO_MODER_MODER3 0xC0u
#define GPIO_MODER_MODER3_0 0x40u
#define GPIO_MODER_MODER4 0x300u
#define GPIO_MODER_MODER4_0 0x100u
#define GPIO_PUPDR_PUPDR3 GPIO_MODER_MODER3
#define GPIO_PUPDR_PUPDR4 GPIO_MODER_MODER4
#define __HAL_RCC_GPIOF_IS_CLK_ENABLED() (rear_test_clock)
#define __NOP() ((void)0)
void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pins, GPIO_PinState level);
GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pin);
#endif
