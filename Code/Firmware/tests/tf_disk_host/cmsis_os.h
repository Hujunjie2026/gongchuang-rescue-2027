/** @file cmsis_os.h @brief TF 块设备的毫秒时基替身，单线程主机测试专用。 */
#include <stdint.h>
uint32_t osKernelGetTickCount(void);
void osDelay(uint32_t ticks);
