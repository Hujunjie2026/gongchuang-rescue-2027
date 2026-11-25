/** @file cmsis_os.h @brief 后侧 I²C 主机测试的 1 ms RTOS tick 边界。 */
#ifndef DTS_REAR_TEST_CMSIS_OS_H
#define DTS_REAR_TEST_CMSIS_OS_H
#include <stdint.h>
uint32_t osKernelGetTickCount(void);
#endif
