/** @file task.h @brief 主机模型记录临界区深度，在模拟等待时注入中断。 */
#pragma once
#include "FreeRTOS.h"
extern unsigned critical_depth;
#define taskENTER_CRITICAL() (++critical_depth)
#define taskEXIT_CRITICAL() (--critical_depth)
TickType_t xTaskGetTickCount(void);
