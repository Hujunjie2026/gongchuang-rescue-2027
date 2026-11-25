/** @file stream_buffer.h @brief UART 主机测试替代 FreeRTOS 单写单读字节队列。 */
#pragma once
#include <stddef.h>
#include "FreeRTOS.h"
typedef struct test_stream *StreamBufferHandle_t;
StreamBufferHandle_t xStreamBufferCreate(size_t capacity, size_t trigger);
size_t xStreamBufferSendFromISR(StreamBufferHandle_t, const void *, size_t, BaseType_t *);
size_t xStreamBufferReceive(StreamBufferHandle_t, void *, size_t, TickType_t);
BaseType_t xStreamBufferReset(StreamBufferHandle_t);
