/**
 * @file i2c_bus.h
 * @brief I²C1 / I²C2 主机收发的薄封装：每条总线一把互斥锁、中断方式收发、出错自动恢复总线。模块前缀 i2c_bus_。
 *
 * 依据：Docs/hardware/pinmap.md §2：I²C1 = PB6 SCL / PB7 SDA（BMI323，以后加 DTS6012M 后），
 * I²C2 = PB10 SCL / PB11 SDA（SEN0628 独占）；I²C1 400 kHz，I²C2 100 kHz（模块上拉 10 kΩ + 电平转换，400 kHz 上升沿不够，
 * pinmap.md §2；Firmware.ioc，i2c.c）。
 * pinmap §3 给 I²C1/I²C2 的接收预留了 DMA1 S0/S3，但 .ioc 里还没开；目前单次最多 32 字节，
 * 用中断方式（HAL_I2C_Master_*_IT）收发、任务阻塞等信号量，CPU 不空转。以后要 DMA 时接口不变。
 *
 * 出错恢复：超时或总线错误（BERR / ARLO）后按 STM32F40x 勘误 ES0182 §2.5（I²C 模拟滤波器可能让
 * BUSY 位卡住，待核实: 章节号）的做法：反初始化 → SCL 手动打 9 个时钟让从机释放 SDA → 产生 STOP → 重新初始化。
 * 从机没应答（NACK，例如传感器还没上电）不算总线故障，不做恢复。
 */
#ifndef I2C_BUS_H
#define I2C_BUS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/** 总线编号 */
typedef enum
{
    I2C_BUS_1 = 0, /**< I²C1：BMI323（地址 0x4A）、以后的 DTS6012M 后 */
    I2C_BUS_2,     /**< I²C2：SEN0628 点阵激光（地址 0x33） */
    I2C_BUS_COUNT
} i2c_bus_t;

/** 一次收发的结果 */
typedef enum
{
    I2C_BUS_OK = 0,      /**< 成功 */
    I2C_BUS_NACK,        /**< 从机没应答（不在线、没上电、地址错）；总线本身正常 */
    I2C_BUS_ERR,         /**< 总线错误或仲裁丢失，已恢复总线 */
    I2C_BUS_TIMEOUT,     /**< 超时没完成，已恢复总线 */
    I2C_BUS_BAD_ARG      /**< 参数非法（长度 0 或超过 I2C_BUS_XFER_MAX），没有动总线 */
} i2c_bus_result_t;

/** 每条总线的累计统计（上电以来，不清零） */
typedef struct
{
    uint32_t xfers;    /**< 成功完成的收发次数 */
    uint32_t nacks;    /**< 从机无应答次数 */
    uint32_t errors;   /**< 总线错误 / 仲裁丢失次数 */
    uint32_t timeouts; /**< 超时次数 */
    uint32_t recovers; /**< 执行总线恢复的次数（= errors + timeouts，恢复本身失败另记在 errors 里） */
    uint32_t last_err; /**< 最近一次失败的 HAL ErrorCode（HAL_I2C_ERROR_*：1 BERR、2 ARLO、4 AF、8 OVR）；
                            启动就失败（HAL_BUSY 等）记 0x80000000 | HAL 返回值 */
} i2c_bus_stats_t;

/** 单次收发最大字节数：SEN0628 驱动库按 32 字节分块（DFRobot_MatrixLidar.cpp IIC_MAX_TRANSFER），留一倍余量 */
#define I2C_BUS_XFER_MAX 64u

/**
 * @brief 创建两条总线的互斥锁和完成信号量。
 *
 * 在 osKernelInitialize() 之后、第一次收发之前调用一次（app_start() 里）；创建失败调用 Error_Handler()。
 * 外设本身由 CubeMX 的 MX_I2Cx_Init() 初始化，这里不重复。
 */
void i2c_bus_init(void);

/**
 * @brief 主机写：START → 地址 + W → buf[0..len-1] → STOP。
 * @param bus        总线
 * @param addr7      7 位从机地址（0x08..0x77）
 * @param buf        要写的字节
 * @param len        字节数，1..I2C_BUS_XFER_MAX
 * @param timeout_ms 等待完成的上限（ms），≥ 1；每字节 400 kHz 约 25 µs、100 kHz 约 90 µs
 * @return 见 i2c_bus_result_t
 *
 * 阻塞到完成或超时；只能在任务里调用，不能在中断里调用。同一总线上的调用互斥，可以多个任务同时用。
 */
i2c_bus_result_t i2c_bus_write(i2c_bus_t bus, uint8_t addr7, const uint8_t *buf, size_t len,
                               uint32_t timeout_ms);

/**
 * @brief 主机读：START → 地址 + R → 读 len 字节（最后一个字节 NACK）→ STOP。
 * @param bus        总线
 * @param addr7      7 位从机地址
 * @param buf        接收缓冲，len 字节
 * @param len        字节数，1..I2C_BUS_XFER_MAX
 * @param timeout_ms 等待完成的上限（ms），≥ 1
 * @return 见 i2c_bus_result_t；失败时 buf 内容无意义
 *
 * 调用约束同 i2c_bus_write()。
 */
i2c_bus_result_t i2c_bus_read(i2c_bus_t bus, uint8_t addr7, uint8_t *buf, size_t len,
                              uint32_t timeout_ms);

/**
 * @brief 探测一个地址上有没有从机应答（只发地址 + W，不传数据，即「零字节写」）。
 * @param bus   总线
 * @param addr7 7 位地址
 * @return 有应答返回 true
 *
 * 轮询方式（HAL_I2C_IsDeviceReady，尝试 1 次、超时 2 ms），只用于命令行扫描总线；不计入统计。
 * 阻塞，只能在任务里调用。
 */
bool i2c_bus_probe(i2c_bus_t bus, uint8_t addr7);

/**
 * @brief 读出一条总线的累计统计。
 * @param bus 总线
 * @param out 输出
 *
 * 各计数器是 32 位对齐变量，单独读是原子的；几个计数器之间不保证是同一时刻的快照，统计用途足够。任意任务可调。
 */
void i2c_bus_get_stats(i2c_bus_t bus, i2c_bus_stats_t *out);

/**
 * @brief 读 SCL / SDA 引脚此刻的电平（排查接线用：空闲时两根线都应是高电平）。
 * @param bus 总线
 * @param scl 输出 SCL 电平，1 = 高
 * @param sda 输出 SDA 电平，1 = 高
 *
 * 引脚处于复用功能时输入缓冲仍然有效，读 IDR 就是引脚真实电平（RM0090 §8.3.11）。任意任务可调。
 */
void i2c_bus_lines(i2c_bus_t bus, int *scl, int *sda);

/**
 * @brief 接线诊断：分别把 SCL、SDA 拉低，读回是否真的变低（有器件推挽输出顶着高电平时拉不低）。
 * @param bus     总线
 * @param scl_low 输出：SCL 拉低后读到低电平为 1
 * @param sda_low 输出：SDA 拉低后读到低电平为 1
 *
 * 期间外设反初始化、引脚改成开漏输出，结束后按 bus_recover 的流程恢复（打 9 个时钟 + STOP + 重新初始化）。
 * 持有总线锁，阻塞约 0.2 ms；只能在任务里调用。
 */
void i2c_bus_line_test(i2c_bus_t bus, int *scl_low, int *sda_low);

/**
 * @brief 结果码转短字符串（命令行打印用）。
 * @param r 结果码
 * @return 静态字符串，例如 "ok" "nack" "timeout"
 */
const char *i2c_bus_result_str(i2c_bus_result_t r);

#endif /* I2C_BUS_H */
