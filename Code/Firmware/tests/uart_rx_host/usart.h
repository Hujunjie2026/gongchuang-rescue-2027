/** @file usart.h @brief 主机模拟 HAL 接收状态与 DMA 使能位，见 stm32f4xx_hal_uart.c。 */
#pragma once
#include <stddef.h>
#include <stdint.h>
typedef enum { HAL_OK, HAL_ERROR, HAL_BUSY } HAL_StatusTypeDef;
enum { HAL_UART_STATE_READY = 1, HAL_UART_STATE_BUSY_RX, DMA_SxCR_EN = 1, HAL_DMA_STATE_READY = 1 };
enum { HAL_UART_ERROR_ORE = 8, HAL_UART_ERROR_FE = 4, HAL_UART_ERROR_NE = 2, HAL_UART_ERROR_PE = 1 };
typedef struct { unsigned CR; } DMA_Stream_TypeDef;
typedef struct { DMA_Stream_TypeDef *Instance; unsigned State; } DMA_HandleTypeDef;
typedef struct {
    void *Instance;
    DMA_HandleTypeDef *hdmarx;
    unsigned RxState, ErrorCode;
    struct { uint32_t BaudRate; } Init;
} UART_HandleTypeDef;
extern UART_HandleTypeDef huart1, huart2, huart3, huart4, huart6;
HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *, uint8_t *, uint16_t);
HAL_StatusTypeDef HAL_UART_Abort(UART_HandleTypeDef *);
HAL_StatusTypeDef HAL_UART_Init(UART_HandleTypeDef *);
