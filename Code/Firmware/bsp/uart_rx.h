/**
 * @file uart_rx.h
 * @brief USART1 接收：DMA 循环接收 + 空闲中断，把收到的字节交给命令行任务。模块前缀 uart_rx_。
 *
 * 依据：Docs/hardware/pinmap.md §3「DMA2 S2 通道 4：USART1_RX」，CubeMX 中配置为 Circular 模式（usart.c）。
 * 本模块只搬运字节；把字节切成行由 protocol/line_asm 负责，在命令行任务里完成。
 */
#ifndef UART_RX_H
#define UART_RX_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/**
 * @brief 创建接收用的流缓冲区并启动 DMA 接收。
 * @return 成功返回 true；流缓冲区创建失败（堆不够）或 HAL 启动失败返回 false
 *
 * 在命令行任务开始时调用一次（调度器已经运行）。不能在中断里调用。
 */
bool uart_rx_start(void);

/**
 * @brief 取出已经收到的字节，没有数据时阻塞等待。
 * @param buf        存放数据的缓冲区
 * @param cap        buf 的容量（字节），≥ 1
 * @param timeout_ms 最长等待时间（ms），传 UINT32_MAX 表示一直等
 * @return 实际取到的字节数，超时返回 0；uart_rx_start() 失败过则立即返回 0
 *
 * 只允许一个任务调用（FreeRTOS 流缓冲区要求只有一个读者），目前是命令行任务。不能在中断里调用。
 */
size_t uart_rx_read(uint8_t *buf, size_t cap, uint32_t timeout_ms);

/**
 * @brief 因流缓冲区满而丢弃的字节数，供诊断打印。
 * @return 上电以来累计丢弃的字节数
 */
uint32_t uart_rx_dropped_bytes(void);

/**
 * @brief 接收出错（溢出、帧错误、噪声）后重启接收的累计次数，供诊断打印。
 * @return 上电以来的重启次数
 */
uint32_t uart_rx_restart_count(void);

/**
 * @brief USART1 接收事件：把 DMA 新写入的数据推进流缓冲区。
 * @param pos DMA 已写到的位置，取值 1..接收缓冲区长度（见 uart_rx.c 文件头）
 *
 * 只由 HAL_UARTEx_RxEventCallback() 在 USART1 或 DMA2 Stream2 中断里调用（uart_cb.c）。
 */
void uart_rx_on_event_from_isr(uint16_t pos);

/**
 * @brief USART1 出错：如果 HAL 中止了接收，就重启循环接收。
 *
 * 只由 HAL_UART_ErrorCallback() 在中断里调用（uart_cb.c）。
 */
void uart_rx_on_error_from_isr(void);

#endif /* UART_RX_H */
