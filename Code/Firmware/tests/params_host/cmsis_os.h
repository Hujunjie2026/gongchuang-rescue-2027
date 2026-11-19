/** @file cmsis_os.h @brief 参数主机测试的 CMSIS 互斥锁边界（仅实现 params.c 使用的接口）。 */
#ifndef PARAMS_HOST_CMSIS_OS_H
#define PARAMS_HOST_CMSIS_OS_H
#include <stdint.h>
typedef void *osMutexId_t;
typedef struct
{
    const char *name;
    uint32_t attr_bits;
} osMutexAttr_t;
#define osMutexPrioInherit 2u
#define osWaitForever UINT32_MAX
osMutexId_t osMutexNew(const osMutexAttr_t *attr);
int osMutexAcquire(osMutexId_t mutex, uint32_t timeout);
int osMutexRelease(osMutexId_t mutex);
#endif
