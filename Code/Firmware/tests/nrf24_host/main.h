/** @file main.h @brief nRF24 主机测试的 CE / CSN 引脚边界，见 Docs/hardware/pinmap.md §2。 */
#ifndef NRF24_HOST_MAIN_H
#define NRF24_HOST_MAIN_H
#include <stdint.h>
typedef struct { uint32_t unused; } GPIO_TypeDef;
typedef enum { GPIO_PIN_RESET, GPIO_PIN_SET } GPIO_PinState;
extern GPIO_TypeDef radio_port;
#define NRF_CE_GPIO_Port (&radio_port)
#define NRF_CSN_GPIO_Port (&radio_port)
#define NRF_CE_Pin (1u << 6)
#define NRF_CSN_Pin (1u << 7)
void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState state);
void Error_Handler(void);
#endif
