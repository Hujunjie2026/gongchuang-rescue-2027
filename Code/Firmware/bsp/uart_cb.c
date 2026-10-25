/**
 * @file uart_cb.c
 * @brief HAL 串口回调的统一分发：把 HAL 的弱定义回调按串口实例转给各模块的 *_from_isr 函数。
 *
 * 为什么单独一个文件：HAL 的每个回调（HAL_UART_TxCpltCallback 等）全工程只能有一个强定义，
 * 却要服务多个串口、多个模块。集中在这里分发，各模块之间就不用互相依赖。
 *   - 接收（所有口）→ bsp/uart_rx（模块内部按 huart 找实例，不是它管理的口自动忽略）
 *   - 发送：USART1 → 日志模块 bsp/log；其他口 → bsp/uart_tx
 *
 * 所有回调都在中断里执行（各串口和 DMA 中断的优先级都是 5，见 usart.c、dma.c），
 * 被调用的函数只能使用中断安全的 FreeRTOS 接口。
 */
#include "log.h"
#include "uart_rx.h"
#include "uart_tx.h"
#include "usart.h"

/**
 * @brief HAL 发送完成回调（覆盖 HAL 的弱定义）。
 * @param huart 发生事件的串口句柄
 *
 * USART1：一段日志 DMA 发完，交给日志模块接着发下一段；其他口：唤醒 uart_tx_send() 的调用者。
 */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
        log_on_tx_cplt_from_isr();
    }
    else
    {
        uart_tx_on_cplt_from_isr(huart);
    }
}

/**
 * @brief HAL 接收事件回调（覆盖弱定义），ReceiveToIdle 系列接口在半满、满、空闲时调用。
 * @param huart 发生事件的串口句柄
 * @param pos   DMA 已写到的位置（字节），含义见 uart_rx.c 文件头
 */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t pos)
{
    uart_rx_on_event_from_isr(huart, pos);
}

/**
 * @brief HAL 串口错误回调（覆盖弱定义）。
 * @param huart 发生错误的串口句柄
 *
 * 收、发两个方向各自判断要不要恢复：接收被中止就重启；USART1 发送 DMA 出错由日志模块重发，
 * 其他口的发送出错由 uart_tx 以失败结束这次发送。
 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    // 顺序有讲究：先交给接收模块。它在接收被中止时重启 DMA，HAL 重启时会清掉 ErrorCode，
    // 之后发送模块检查 ErrorCode 里的 DMA 错误位时，就不会把「接收 DMA 出错」误判成发送失败
    uart_rx_on_error_from_isr(huart);
    if (huart->Instance == USART1)
    {
        log_on_uart_error_from_isr();
    }
    else
    {
        uart_tx_on_error_from_isr(huart);
    }
}
