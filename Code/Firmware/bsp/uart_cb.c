/**
 * @file uart_cb.c
 * @brief HAL 串口回调的统一分发：把 HAL 的弱定义回调按串口实例转给各模块的 *_from_isr 函数。
 *
 * 为什么单独一个文件：HAL 的每个回调（HAL_UART_TxCpltCallback 等）全工程只能有一个强定义，
 * 却要服务多个串口、多个模块。集中在这里分发，各模块之间就不用互相依赖
 * （例如接收模块不必知道日志模块的存在）。以后 USART2/3/6、UART4 加入时，在这里按 Instance 加分支。
 *
 * 所有回调都在中断里执行（USART1 和 DMA2 Stream2/7 的优先级都是 5，见 usart.c、dma.c），
 * 被调用的函数只能使用以 FromISR 结尾的 FreeRTOS 接口。
 */
#include "log.h"
#include "uart_rx.h"
#include "usart.h"

/**
 * @brief HAL 发送完成回调（覆盖 HAL 的弱定义）。
 * @param huart 发生事件的串口句柄
 *
 * USART1：一段日志 DMA 发完，交给日志模块接着发下一段。
 */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
        log_on_tx_cplt_from_isr();
    }
}

/**
 * @brief HAL 接收事件回调（覆盖弱定义），ReceiveToIdle 系列接口在半满、满、空闲时调用。
 * @param huart 发生事件的串口句柄
 * @param pos   DMA 已写到的位置（字节），含义见 uart_rx.c 文件头
 *
 * USART1：交给命令行接收模块。
 */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t pos)
{
    if (huart->Instance == USART1)
    {
        uart_rx_on_event_from_isr(pos);
    }
}

/**
 * @brief HAL 串口错误回调（覆盖弱定义）。
 * @param huart 发生错误的串口句柄
 *
 * USART1：收、发两个方向各自判断要不要恢复（接收被中止就重启，发送 DMA 出错就重发）。
 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
        uart_rx_on_error_from_isr();
        log_on_uart_error_from_isr();
    }
}
