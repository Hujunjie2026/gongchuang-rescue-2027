/**
 * @file app.h
 * @brief 应用层启动入口：创建各模块的 RTOS 对象和任务。
 *
 * 由 CubeMX 生成的 MX_FREERTOS_Init()（Core/Src/freertos.c，USER CODE RTOS_THREADS 区块）调用。
 */
#ifndef APP_H
#define APP_H

/**
 * @brief 创建互斥锁、启动底盘外设（电机 PWM 滑行、编码器计数），再创建应用任务（心跳、命令行）。
 *
 * 必须在 osKernelInitialize() 之后、osKernelStart() 之前调用一次，且在 MX_TIM1/3/4_Init() 之后。
 * 不能在中断里调用。创建失败（堆不够）或外设启动失败时进入 Error_Handler()，
 * 因为缺任何一个任务或外设，台架固件都没有意义。
 */
void app_start(void);

#endif /* APP_H */
