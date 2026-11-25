/**
 * @file app.c
 * @brief 应用层启动入口的实现，接口说明见 app.h。
 *
 * 任务一览（FreeRTOS 堆 32 KB，见 FreeRTOSConfig.h configTOTAL_HEAP_SIZE；
 * 优先级按 Docs/plan/system-design.md §10 的任务表）：
 *   | 任务        | 优先级     | 栈   | 作用                                    |
 *   | safety      | High       | 2 KB | 1 kHz 轮询 KEY0 一键启动、比赛模式锁（safety_task.h） |
 *   | imu         | AboveNormal| 2 KB | BMI323 100 Hz 轮询（sensors.h）           |
 *   | tof         | AboveNormal| 2 KB | SEN0628 8×8 约 15 Hz 轮询（sensors.h）    |
 *   | vision_link | Normal     | 2 KB | MaixCAM2 链路收发、时间同步（vision_link.h） |
 *   | hwt         | Normal     | 1.25 KB | USART3 被动解析、发布航向快照（hwt101.h） |
 *   | dts         | BelowNormal| 1.5 KB（静态） | UART4 右、USART6 左、PF3/PF4 后测距；不驱动执行器 |
 *   | telemetry   | BelowNormal| 2 KB | nRF 遥测 20 Hz、PING/PARAM 应答、比赛模式把关（telemetry.h） |
 *   | heartbeat   | Low1       | 1 KB | LED0 1 Hz 闪烁、LED1 自检状态、临时喂狗   |
 *   | cli         | Low        | 4 KB | 启动信息、自检、命令行                    |
 * cli 在表中为「最低」；heartbeat 只比它高一级：每次只运行几 µs，
 * 自检或打印时 LED 节奏也不受 cli 影响，同时不会挡住以后加入的控制、估计等任务。
 */
#include "app.h"

#include "battery.h"
#include "cli_task.h"
#include "dts_task.h"
#include "cmsis_os.h"
#include "encoder.h"
#include "heartbeat.h"
#include "hwt101.h"
#include "i2c_bus.h"
#include "log.h"
#include "main.h"
#include "motor.h"
#include "nrf24.h"
#include "params.h"
#include "route_test.h"
#include "safety_task.h"
#include "sensors.h"
#include "telemetry.h"
#include "spi1.h"
#include "uart_tx.h"
#include "vision_link.h"
#include "w25q16.h"

/** 心跳任务栈：只写 GPIO、不打印，256 个字（1 KB）绰绰有余 */
#define HEARTBEAT_STACK_BYTES (256u * 4u)
/** 命令行任务栈：log_printf 实测栈帧 288 字节（-fstack-usage）+ newlib vsnprintf 约 0.5–1 KB
 *  + 调用链，给 1024 个字（4 KB）留足余量 */
#define CLI_STACK_BYTES (1024u * 4u)

static const osThreadAttr_t heartbeat_attr = {
    .name = "heartbeat",
    .stack_size = HEARTBEAT_STACK_BYTES,
    .priority = osPriorityLow1,
};

static const osThreadAttr_t cli_attr = {
    .name = "cli",
    .stack_size = CLI_STACK_BYTES,
    .priority = osPriorityLow,
};

void app_start(void)
{
    // 先建共享资源的锁，再建会用到它们的任务
    log_init();
    spi1_init();
    w25q16_create_lock();
    i2c_bus_init();
    params_init();
    nrf24_create_lock();
    uart_tx_init();

    // 底盘外设：电机 PWM 启动后两路都是滑行（上电默认停止），编码器开始计数；自检不驱动电机
    motor_init();
    encoder_init();
    battery_init();

    // 任务创建失败只可能是堆不够，属于配置错误，直接停机
    if (osThreadNew(heartbeat_task, NULL, &heartbeat_attr) == NULL ||
        osThreadNew(cli_task, NULL, &cli_attr) == NULL)
    {
        Error_Handler();
    }
    // 比赛模式锁（一键启动）、MaixCAM2 链路、nRF 遥测、I²C 传感器任务（内部创建，失败同样停机）
    safety_start();
    vision_link_start();
    hwt101_start();
    telemetry_start();
    sensors_start();
    dts_task_start();
    route_test_start();
}
