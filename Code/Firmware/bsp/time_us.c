/**
 * @file time_us.c
 * @brief 32 位微秒时间戳（TIM2）的实现，接口说明见 time_us.h。
 *
 * TIM2 的预分频和周期由 CubeMX 在 tim.c 里配置（Prescaler = 83，Period = 0xFFFFFFFF），
 * 本文件只负责启动计数和读数。
 */
#include "time_us.h"

#include "tim.h"

/** time_us64() 上次读到的 32 位计数值，用来判断有没有回绕 */
static uint32_t last_low_us;
/** 64 位时间戳的高 32 位，每检测到一次回绕加 1 */
static uint32_t high_word;

void time_init(void)
{
    // 只计数、不开更新中断：32 位计数器 71 分钟才溢出一次，回绕交给 time_us64() 软件处理
    HAL_TIM_Base_Start(&htim2);
}

uint32_t time_us(void)
{
    // TIM2 是 32 位定时器，CNT 寄存器直接就是微秒数（1 MHz 计数，见文件头）
    return __HAL_TIM_GET_COUNTER(&htim2);
}

uint64_t time_us64(void)
{
    uint64_t t_us;

    // 临界区：读计数器、比较、更新高位这三步必须一气呵成，否则两个任务同时调用会重复进位
    // 保存原 PRIMASK：TIM6 与任务共享回绕计数，已屏蔽的调用者不能在返回时被提前开中断。
    uint32_t previous_mask = __get_PRIMASK();
    __disable_irq();
    uint32_t low_us = time_us();
    // 这次读数比上次小，说明计数器从 0xFFFFFFFF 回绕到了 0，高位进 1
    if (low_us < last_low_us)
    {
        high_word++;
    }
    last_low_us = low_us;
    t_us = ((uint64_t)high_word << 32) | low_us;
    __set_PRIMASK(previous_mask);

    return t_us;
}
