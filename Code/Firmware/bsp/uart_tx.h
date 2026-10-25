/**
 * @file uart_tx.h
 * @brief 多串口阻塞发送：有发送 DMA 的口用 DMA，否则用中断；发完才返回。模块前缀 uart_tx_。
 *
 * 依据：Docs/hardware/pinmap.md §3：USART2_TX 用 DMA1 S6；USART3、UART4、USART6 的发送数据量小，用中断。
 * USART1 的发送归日志模块（bsp/log.h，环形缓冲 + DMA）所有，本模块不接管：对 UART_PORT_1 直接返回 false。
 * 接口草案 2026-10-25 经用户确认。HAL 回调在 uart_cb.c 里按 huart 分发到本模块的 *_from_isr 函数。
 */
#ifndef UART_TX_H
#define UART_TX_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "uart_port.h"

/**
 * @brief 创建各口的互斥锁和完成信号量。
 *
 * 在 osKernelInitialize() 之后、第一次 uart_tx_send() 之前调用一次（app_start()）。不能在中断里调用。
 * 创建失败（堆不够）时进入 Error_Handler()。
 */
void uart_tx_init(void);

/**
 * @brief 发送一段数据，发完（最后一个字节移出移位寄存器前，见下）才返回。
 * @param port       串口编号，UART_PORT_2/3/4/6；UART_PORT_1 和未配置的口返回 false
 * @param data       数据；DMA 发送期间直接从这里读取，所以函数返回前不能改动
 * @param len        字节数，1..65535（HAL 的长度参数是 16 位）
 * @param timeout_ms 最长等待时间（ms），含等锁的时间；超时会中止这次发送
 * @return 全部发出返回 true；参数非法、超时或发送出错返回 false
 *
 * 「发完」以 HAL 的发送完成回调为准（TC 标志：最后一个停止位已发出）。多个任务可以同时调用同一个口，
 * 内部用互斥锁排队，每次调用的数据不会交错。只能在任务里调用，不能在中断里调用。
 */
bool uart_tx_send(uart_port_t port, const uint8_t *data, size_t len, uint32_t timeout_ms);

/**
 * @brief 发送完成：唤醒等待的发送者。
 * @param huart 发生事件的串口句柄（不是本模块管理的口时忽略）
 *
 * 只由 HAL_UART_TxCpltCallback() 在中断里调用（uart_cb.c）。
 */
void uart_tx_on_cplt_from_isr(UART_HandleTypeDef *huart);

/**
 * @brief 串口出错：如果正在发送且 HAL 已中止发送，以失败结束这次发送。
 * @param huart 发生错误的串口句柄（不是本模块管理的口时忽略）
 *
 * 只由 HAL_UART_ErrorCallback() 在中断里调用（uart_cb.c）。
 */
void uart_tx_on_error_from_isr(UART_HandleTypeDef *huart);

#endif /* UART_TX_H */
