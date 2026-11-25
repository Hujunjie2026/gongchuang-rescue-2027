/** @file sample_log.h
 * @brief T7 单轮采集档案，生产点与单位见 measurement-guide.md T3/T5/T7/T13。
 * 导出由 248 B 定长块组成。每块 SLG1 + u16LE 有效事件字节数 + 完整事件 + 零填充。
 * 每事件为类型 u8、载荷长度 u8、TIM2 读完/解帧时刻 u32LE (µs，模 2^32)、载荷。
 * 各通道按接受次序交织；同值也逐次保存。时标是主控观测时刻。
 */
#ifndef SAMPLE_LOG_H
#define SAMPLE_LOG_H
#include <stdbool.h>
#include <stdint.h>

/** 无线/有线状态值共用。查询只读 RAM，可在运行中调用。 */
typedef enum {
    SAMPLE_MEDIA_UNKNOWN, SAMPLE_MEDIA_ABSENT, SAMPLE_MEDIA_READY, SAMPLE_MEDIA_WRITING,
    SAMPLE_MEDIA_FULL, SAMPLE_MEDIA_IO, SAMPLE_MEDIA_STOPPED, SAMPLE_MEDIA_READ_ONLY,
    SAMPLE_MEDIA_PENDING, SAMPLE_MEDIA_BACKPRESSURE
} sample_media_state_t;
uint8_t sample_log_media_state(void);
/** @brief 空闲时由路线任务发布刚探测的介质状态，绝不在 ISR 探卡。 */
void sample_log_idle_media(uint8_t state);

#define SAMPLE_LOG_QUEUE_BLOCKS 256u /**< F407 CCM，256×248 B，全部仅 CPU 访问。 */
typedef enum {
    SAMPLE_HWT = 1,      /**< 11 个线路字节；0x52、0x53 各自独立。 */
    SAMPLE_BMI,          /**< 6 个 i16LE：加速度 XYZ（±8g）、角速度 XYZ（±1000 dps）。 */
    SAMPLE_TOF,          /**< 64 个 u16LE，行优先，毫米。 */
    SAMPLE_DTS_RIGHT,    /**< 完整 23 B UART 测量帧，含无目标。 */
    SAMPLE_DTS_LEFT,     /**< 同上，左向独立。 */
    SAMPLE_DTS_REAR,     /**< I²C 距离寄存器 u16LE，毫米，含超量程。 */
    SAMPLE_ENCODER,      /**< TIM6 每毫秒累计 A/B，2 个 i32LE，counts。 */
    SAMPLE_BATTERY,      /**< 一次成功读取的平均 ADC 码和 mV，2 个 u32LE。 */
    SAMPLE_ROUTE,        /**< 旧版 T7 路线快照原样 64 B，格式见 route_runner.c。 */
    SAMPLE_ADC           /**< 每次成功的 ADC 转换原码，u16LE，0..4095。 */
} sample_type_t;

/** @brief 由路线任务在静止准备期间开轮；id 须高于已清除轮号。 */
bool sample_log_begin(uint32_t id);
/** @brief 捕获一个成功样本，data 为上表所述小端载荷（STM32 原生小端），n 为字节数。
 * 任务及 TIM6 中断可用，无阻塞、无 I/O，立即复制。关轮、容量不足或背压时返回 false。
 */
bool sample_log_capture(sample_type_t type, uint32_t t_us, const void *data, uint8_t n);
/** @brief 记录一份 64 B 路线快照，打上 TIM2 时标；仅路线任务。 */
bool sample_log_route(const uint8_t data[64]);
/** @brief 显式 STOP 撤驱动后立即冻结传感器入口；仍允许记录停车路线快照。 */
void sample_log_stop(void);
/** @brief 停止接受样本并等待已入队块提交；停车后由路线任务调用。 */
bool sample_log_finish(bool partial);
#endif
