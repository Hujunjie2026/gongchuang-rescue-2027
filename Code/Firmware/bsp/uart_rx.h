/**
 * @file uart_rx.h
 * @brief 多串口接收：每个串口一个实例，DMA 循环接收 + 空闲中断，把字节经流缓冲区交给读取任务。模块前缀 uart_rx_。
 *
 * 依据：Docs/hardware/pinmap.md §3 的 DMA 分配（USART1_RX DMA2 S2、USART2_RX DMA1 S5、USART3_RX DMA1 S1、
 * UART4_RX DMA1 S2、USART6_RX DMA2 S1），各口在 CubeMX 中配置为 Circular 模式（usart.c）。
 * 接口草案 2026-10-25 经用户确认（codebase-design：深模块，实例表、缓冲区大小、回绕处理都藏在内部）。
 *
 * 本模块只搬运字节；切行（protocol/line_asm）、组帧（protocol/loop_pkt、maix_link）由读取任务完成。
 * HAL 回调统一在 uart_cb.c 里按 huart 分发到本模块的 *_from_isr 函数。
 * 串口编号与句柄的对应见 uart_port.h；UART4、USART6 还没有在 .ioc 里配置，对它们 uart_rx_start() 返回 false。
 *
 * 已知限制：接收出错（ORE/FE/NE）时 HAL 中止 DMA，缓冲区里还没交出去的那一段（上次位置到出错位置）会丢失，
 * 这部分既不计入 rx_bytes 也不计入 dropped_bytes；上层协议靠序号和 CRC 发现。
 */
#ifndef UART_RX_H
#define UART_RX_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "uart_port.h"

/** 一个串口的接收统计，全部从上电累计（32 位，满了回绕） */
typedef struct
{
    uint32_t rx_bytes;      /**< DMA 收到并推进流缓冲区（或因满而丢弃）的总字节数 */
    uint32_t dropped_bytes; /**< 流缓冲区满而丢弃的字节数（读取任务跟不上） */
    uint32_t restarts;      /**< 接收出错后重启 DMA 的次数 */
    uint32_t err_ore;       /**< 溢出错误次数（ORE：上一个字节还没被 DMA 取走，新字节又来了） */
    uint32_t err_fe;        /**< 帧错误次数（FE：停止位不是 1，常见于波特率不对或线路干扰） */
    uint32_t err_ne;        /**< 噪声错误次数（NE：一位的三次采样不一致） */
    uint32_t err_pe;        /**< 校验错误次数（PE：本工程都是无校验，正常应为 0） */
} uart_rx_stats_t;

/**
 * @brief 创建该口的流缓冲区并启动 DMA 循环接收。
 * @param port 串口编号
 * @return 成功（或之前已经启动过）返回 true；端口未在 .ioc 配置、流缓冲区创建失败（堆不够）或 HAL 启动失败返回 false
 *
 * 必须在调度器运行后调用，不能在中断里调用。同一个口重复调用直接返回 true，不会重复创建。
 * 不可重入：同一个口不要被两个任务同时首次启动（实际由各口的唯一使用者在自己的任务开头调用）。
 */
bool uart_rx_start(uart_port_t port);

/**
 * @brief 改一个已启动口的波特率：中止收发 → 重新初始化 → 清空流缓冲区 → 重启 DMA 接收。
 * @param port 串口编号（必须已经 uart_rx_start）
 * @param baud 新波特率（bps）
 * @return 成功返回 true
 *
 * 用于 HWT101 波特率自动识别（devices/hwt101.h）。调用方必须是该口唯一的读者，且此刻没有在发送；
 * 正在收的半个字节和缓冲区里的旧数据会被丢掉。只能在任务里调用。
 */
bool uart_rx_set_baud(uart_port_t port, uint32_t baud);

/**
 * @brief 取出该口已经收到的字节，没有数据时阻塞等待。
 * @param port       串口编号
 * @param buf        存放数据的缓冲区
 * @param cap        buf 的容量（字节），≥ 1
 * @param timeout_ms 最长等待时间（ms）；0 = 不等，UINT32_MAX = 一直等
 * @return 实际取到的字节数，超时返回 0；该口没有启动成功时立即返回 0
 *
 * **每个口只允许一个读取任务**（FreeRTOS 流缓冲区要求单读者）。不能在中断里调用。
 */
size_t uart_rx_read(uart_port_t port, uint8_t *buf, size_t cap, uint32_t timeout_ms);

/**
 * @brief 读取该口的接收统计。
 * @param port 串口编号；无效编号时 out 清零
 * @param out  输出
 *
 * 各字段分别是 32 位原子读，但整组不是在同一瞬间取的（中断可能在中途更新），只用于诊断显示和前后差值统计。
 * 可在任意任务里调用。
 */
void uart_rx_get_stats(uart_port_t port, uart_rx_stats_t *out);

/**
 * @brief 接收事件：把 DMA 新写入的数据推进对应口的流缓冲区。
 * @param huart 发生事件的串口句柄（不是本模块管理的口时忽略）
 * @param pos   DMA 已写到的位置，1..该口 DMA 缓冲区长度（含义见 uart_rx.c 文件头）
 *
 * 只由 HAL_UARTEx_RxEventCallback() 在串口或 DMA 中断里调用（uart_cb.c）。
 */
void uart_rx_on_event_from_isr(UART_HandleTypeDef *huart, uint16_t pos);

/**
 * @brief 串口出错：分类计数；如果 HAL 中止了接收，就重启循环接收。
 * @param huart 发生错误的串口句柄（不是本模块管理的口时忽略）
 *
 * 只由 HAL_UART_ErrorCallback() 在中断里调用（uart_cb.c）。
 */
void uart_rx_on_error_from_isr(UART_HandleTypeDef *huart);

#endif /* UART_RX_H */
