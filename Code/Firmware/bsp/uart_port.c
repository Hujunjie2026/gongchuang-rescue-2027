/**
 * @file uart_port.c
 * @brief 串口编号 ↔ HAL 句柄对照表的实现，接口说明见 uart_port.h。
 */
#include "uart_port.h"

/*
 * UART4、USART6 还没有在 .ioc 里配置，CubeMX 不会生成 huart4/huart6。用弱符号引用：
 * 没有定义时地址为 NULL（GCC/ld 对未定义弱符号的规定），表里就当作「该口不存在」；
 * 以后 .ioc 加上这两个口，CubeMX 生成的强定义自动生效，本文件不用改。
 */
extern UART_HandleTypeDef huart4 __attribute__((weak));
extern UART_HandleTypeDef huart6 __attribute__((weak));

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
    // NULL 句柄要先排除：未配置的口在表里也是 NULL，不能把它们「匹配」上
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
