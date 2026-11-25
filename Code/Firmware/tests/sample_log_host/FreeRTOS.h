/** @file FreeRTOS.h @brief 主机测试只需静态任务占位类型；调度由 test_sample_log.c 驱动。 */
#pragma once
#include <stdint.h>
typedef uint32_t StackType_t;
typedef struct { uint32_t unused; } StaticTask_t;
