/**
 * @file uart_port.h
 * @brief 串口编号与 HAL 句柄的对应关系：uart_rx、uart_tx 共用，新增一个口只改这里和 uart_port.c。模块前缀 uart_port_。
 *
 * 依据：Docs/hardware/pinmap.md §2 的串口分配。UART4、USART6 还没有在 .ioc 里配置，
 * 它们的句柄按弱符号引用（uart_port.c），不存在时 uart_port_handle() 返回 NULL。
 */
#ifndef UART_PORT_H
#define UART_PORT_H

#include <stdbool.h>

#include "usart.h"

/** 串口编号（与 pinmap §2 的用途对应） */
typedef enum
{
    UART_PORT_1 = 0, /**< USART1：PC 命令行（CH340） */
    UART_PORT_2,     /**< USART2：MaixCAM2 链路（MIXHUB 串口 A） */
    UART_PORT_3,     /**< USART3：HWT101 */
    UART_PORT_4,     /**< UART4：DTS6012M 左（尚未在 .ioc 配置） */
    UART_PORT_6,     /**< USART6：DTS6012M 右（尚未在 .ioc 配置） */
    UART_PORT_COUNT, /**< 串口个数，不是一个有效编号 */
} uart_port_t;

/**
 * @brief 取某个口的 HAL 句柄。
 * @param port 串口编号
 * @return 句柄；编号无效或该口没有在 .ioc 配置时返回 NULL
 *
 * 纯查表，可在任意上下文调用（包括中断）。
 */
UART_HandleTypeDef *uart_port_handle(uart_port_t port);

/**
 * @brief 由 HAL 句柄反查串口编号（HAL 回调只给句柄）。
 * @param huart HAL 句柄
 * @param out   找到时写入编号
 * @return 找到返回 true；不是本表里的口（或 huart 为 NULL）返回 false
 *
 * 线性查找 5 项，可在中断里调用。
 */
bool uart_port_from_handle(const UART_HandleTypeDef *huart, uart_port_t *out);

#endif /* UART_PORT_H */
