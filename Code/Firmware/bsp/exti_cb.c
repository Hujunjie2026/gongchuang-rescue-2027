/**
 * @file exti_cb.c
 * @brief HAL 外部中断回调的统一分发：按引脚把 HAL_GPIO_EXTI_Callback 转给各模块的 *_from_isr 函数。
 *
 * 为什么单独一个文件：HAL_GPIO_EXTI_Callback 全工程只能有一个强定义，以后 BMI323 的 INT1/INT2
 * （PF6/PF7，pinmap.md）也要用，集中在这里分发，各模块之间不用互相依赖（同 uart_cb.c 的做法）。
 *   - PG8 NRF_IRQ（EXTI8，下降沿）→ devices/nrf24
 *
 * 回调在中断里执行（EXTI9_5 优先级 5，Core/Src/gpio.c），被调用的函数只能用中断安全的 FreeRTOS 接口。
 */
#include "main.h"
#include "nrf24.h"

/**
 * @brief HAL 外部中断回调（覆盖 HAL 的弱定义）。
 * @param pin 触发中断的引脚掩码（GPIO_PIN_x）；EXTI 线号 = 引脚号，不区分端口
 */
void HAL_GPIO_EXTI_Callback(uint16_t pin)
{
    // GT-24 的 IRQ 低电平有效，下降沿 = 出现了 RX_DR / TX_DS / MAX_RT 之一
    if (pin == NRF_IRQ_Pin)
    {
        nrf24_irq_from_isr();
    }
}
