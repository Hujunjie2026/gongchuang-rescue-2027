/**
 * @file log.h
 * @brief 调试日志：经 USART1（板载 CH340 → 电脑 COM 口）用 DMA 非阻塞发送。模块前缀 log_。
 *
 * 依据：Docs/hardware/pinmap.md §2「PC 调试 / CLI：USART1 PA9/PA10」、§3「DMA2 S7 通道 4：USART1_TX」；
 * 串口参数 115200 8N1（Code/Firmware/README.md §1.2）。
 *
 * 多个任务同时打印时，每次 log_printf() 的内容作为一个整体进入发送环形缓冲区，
 * 不会和别的任务的输出交错；调用方只付出格式化和拷贝的时间，不等串口发完。
 * 注意「一个整体」只针对单次调用：连续几次 log_printf() 之间，别的任务的输出可能插进来。
 */
#ifndef LOG_H
#define LOG_H

#include <stdint.h>

/** 单次 log_printf() 格式化后的最大长度（字节，含结尾 '\0'），更长的部分被截断 */
#define LOG_LINE_MAX 256

/**
 * @brief 创建日志模块用到的互斥锁。
 *
 * 在 osKernelInitialize() 之后、第一次 log_printf() 之前调用一次（app_start() 里）。
 * 不能在中断里调用。
 */
void log_init(void);

/**
 * @brief printf 风格的日志输出。
 * @param fmt printf 格式串；newlib-nano 不支持 %f 和 %lld，64 位数请拆成两个 32 位再打印
 * @return 实际放入发送缓冲区的字节数；缓冲区 100 ms 内腾不出空间时丢弃本条并返回 0
 *
 * 只能在任务里调用（内部要拿互斥锁），**不能在中断里调用**。
 * 会在调用者的栈上用掉约 LOG_LINE_MAX 字节加 vsnprintf 自身的栈，任务栈要留够。
 * 换行请自己写 "\r\n"，方便 Windows 串口工具显示。
 */
int log_printf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));

/**
 * @brief 因发送缓冲区满而被丢弃的日志条数，供诊断打印。
 * @return 上电以来累计丢弃的条数
 *
 * 可在任意任务里调用。
 */
uint32_t log_dropped_count(void);

/**
 * @brief USART1 一段 DMA 发送完成：释放这一段并接着发下一段。
 *
 * 只由 HAL_UART_TxCpltCallback() 在 USART1 中断里调用（uart_cb.c），其他地方不要调用。
 */
void log_on_tx_cplt_from_isr(void);

/**
 * @brief USART1 发送出错（DMA 错误）后恢复发送。
 *
 * 只由 HAL_UART_ErrorCallback() 在中断里调用（uart_cb.c），其他地方不要调用。
 * 只在 HAL 已经把发送状态复位（gState == READY）而本模块还以为在发送时才动作，
 * 把正在发送的那一段从头重发（可能重复几个字节，但不会卡死日志）。
 */
void log_on_uart_error_from_isr(void);

#endif /* LOG_H */
