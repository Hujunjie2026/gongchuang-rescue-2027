/** @file FreeRTOS.h @brief 主机测试采用项目的 32 位毫秒 tick。 */
#pragma once
#include <stdint.h>
typedef uint32_t TickType_t;
typedef int BaseType_t;
#define pdFALSE 0
#define configTICK_RATE_HZ 1000u
#define pdMS_TO_TICKS(ms) ((TickType_t)(ms))
#define portMAX_DELAY UINT32_MAX
#define portYIELD_FROM_ISR(woken) ((void)(woken))
