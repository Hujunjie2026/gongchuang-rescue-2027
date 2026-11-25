/**
 * @file uart_port.c
 * @brief 串口编号 ↔ HAL 句柄对照表的实现，接口说明见 uart_port.h。
 */
#include "uart_port.h"

/** 按 uart_port_t 索引的句柄表 */
static UART_HandleTypeDef *const port_handles[UART_PORT_COUNT] = {
    [UART_PORT_1] = &huart1, [UART_PORT_2] = &huart2, [UART_PORT_3] = &huart3,
    [UART_PORT_4] = &huart4, [UART_PORT_6] = &huart6,
};

UART_HandleTypeDef *uart_port_handle(uart_port_t port)
{
    return ((unsigned)port < UART_PORT_COUNT) ? port_handles[port] : NULL;
}

bool uart_port_from_handle(const UART_HandleTypeDef *huart, uart_port_t *out)
{
    // 只有 HAL 提供的有效句柄才参与端口匹配。
    if (huart == NULL)
    {
        return false;
    }
    for (unsigned i = 0; i < UART_PORT_COUNT; i++)
    {
        if (port_handles[i] == huart)
        {
            *out = (uart_port_t)i;
            return true;
        }
    }
    return false;
}
