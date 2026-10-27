/**
 * @file sensors.h
 * @brief 轮询式 I²C 传感器任务：imu（BMI323，100 Hz）和 tof（SEN0628 8×8，约 15 Hz）。模块前缀 sensors_ / imu_ / tof_。
 *
 * 依据：Docs/plan/system-design.md §10（sensors：BMI323 / 点阵激光轮询，优先级「中高」）、§2 传感器表
 * （VL53L7CX 15–30 Hz）；驱动 devices/bmi323.h、devices/sen0628.h；实测 Docs/tests/measurement-guide.md T13。
 *
 * 两个传感器在不同总线上、各自要阻塞等待（BMI323 写地址后等 1–2 ms，SEN0628 轮询状态字节），
 * 所以各开一个任务，互不拖累。
 *
 * 上电顺序（用户 2026-10-27 要求）：传感器由 GOD6 供电，先插 USB 再开 D157B 时主控先运行、
 * 传感器约 100 ms 后才上电（GOD6 启动延时典型 100 ms，power.md §2.1）。所以初始化失败不是致命错误：
 * 任务每 SENSOR_RETRY_MS 重试一次，一直到在线；连续 SENSOR_BACKOFF_AFTER 次失败后改为每 SENSOR_RETRY_SLOW_MS 一次
 * （传感器不在或接线有问题时，少折腾总线：2026-10-27 I²C2 的两根线被外部推挽顶在高电平，每次重试主控都要和它对拉）。
 * 在线后连续 SENSOR_FAIL_LIMIT 次读失败就回到离线重试。
 * 状态变化时打印一行日志，重试过程中不刷屏。
 */
#ifndef SENSORS_H
#define SENSORS_H

#include <stdbool.h>
#include <stdint.h>

#include "sen0628_calc.h"

/** 一个传感器的运行状态 */
typedef enum
{
    SENSOR_OFFLINE = 0, /**< 没有应答或识别失败，正在定期重试 */
    SENSOR_SETTLING,    /**< 已配置，等待生效（SEN0628 设模式后要等 5 s） */
    SENSOR_ONLINE       /**< 正常采样 */
} sensor_state_t;

/** 一个传感器的累计统计（上电以来） */
typedef struct
{
    sensor_state_t state; /**< 当前状态 */
    uint32_t samples;     /**< 成功读到的样本 / 帧数 */
    uint32_t errors;      /**< 在线时读失败次数 */
    uint32_t init_tries;  /**< 初始化尝试次数（含成功的那次） */
    uint32_t onlines;     /**< 进入在线状态的次数（> 1 说明中途掉线过） */
    uint32_t dups;        /**< 和上一次完全相同的样本 / 帧数（板载 MCU 没刷新数据） */
    uint32_t read_us;     /**< 最近一次成功读取的耗时（µs，含等待） */
    uint32_t read_us_max; /**< 成功读取的最长耗时（µs） */
} sensor_stats_t;

/** 一帧 IMU 数据（物理量） */
typedef struct
{
    uint32_t seq;         /**< 序号，每个新样本 +1（从 1 开始；0 = 还没有数据） */
    uint32_t t_us;        /**< 读完时刻（time_us()，µs） */
    int32_t acc_mg[3];    /**< 加速度 X/Y/Z（mg，传感器坐标系） */
    int32_t gyr_mdps[3];  /**< 角速度 X/Y/Z（mdps = 0.001 °/s） */
} imu_sample_t;

/** 一帧点阵激光数据 */
typedef struct
{
    uint32_t seq;                     /**< 序号，每个新帧 +1（0 = 还没有数据） */
    uint32_t t_us;                    /**< 读完时刻（µs） */
    uint16_t mm[SEN0628_ZONES_8X8];   /**< 距离（mm），行优先 mm[行 × 8 + 列] */
} tof_frame_t;

/** IMU 采样周期（ms）：100 Hz，够俯仰 / 横滚和冲击检测用（冲击以后改由 INT1 中断，pinmap.md） */
#define IMU_PERIOD_MS 10u
/** 点阵激光读取周期（ms）：约 15 Hz。DS13865 Rev 6 p.3 只写「最高 60 Hz」；8×8 模式最高 15 Hz 出自 ST UM3038
 *  （待核实）；实际帧率由板上 RP2040 固件决定，读快了只会读到重复帧（统计 dups，T13） */
#define TOF_PERIOD_MS 66u
/** 离线时的重试间隔（ms）：覆盖「主控先上电、传感器约 100 ms 后才上电」的情况 */
#define SENSOR_RETRY_MS 500u
/** 连续失败多少次后放慢重试（10 次 = 5 s，足够等传感器上电） */
#define SENSOR_BACKOFF_AFTER 10u
/** 放慢后的重试间隔（ms） */
#define SENSOR_RETRY_SLOW_MS 10000u
/** 在线时连续读失败多少次判为掉线 */
#define SENSOR_FAIL_LIMIT 5u

/**
 * @brief 创建 imu、tof 两个任务和数据锁。
 *
 * 在 app_start() 里、i2c_bus_init() 之后调用一次；创建失败（堆不够）进入 Error_Handler()。
 */
void sensors_start(void);

/**
 * @brief 取最新一帧 IMU 数据。
 * @param out 输出
 * @return 已经有过数据返回 true（out->seq ≥ 1）；从没有过返回 false
 *
 * 任意任务可调；内部拿互斥锁拷贝约 40 字节。
 */
bool imu_get(imu_sample_t *out);

/**
 * @brief 取最新一帧点阵激光数据。
 * @param out 输出
 * @return 已经有过数据返回 true
 *
 * 任意任务可调；拷贝约 136 字节。
 */
bool tof_get(tof_frame_t *out);

/**
 * @brief 取 IMU 统计。@param out 输出。任意任务可调。
 */
void imu_get_stats(sensor_stats_t *out);

/**
 * @brief 取点阵激光统计。@param out 输出。任意任务可调。
 */
void tof_get_stats(sensor_stats_t *out);

/**
 * @brief 暂停 / 恢复 tof 任务对 I²C2 的访问（台架命令 `tof probe` 独占总线时用）。
 * @param on true = 暂停
 * @return 暂停时：任务已停在安全点返回 true，2 s 内没停下返回 false；恢复时总是 true
 *
 * 暂停期间任务照常向看门狗报到，状态和统计保持不变。只在命令行任务里调用。
 */
bool tof_pause(bool on);

/**
 * @brief 状态转短字符串（命令行打印用）。
 * @param s 状态
 * @return "offline" / "settling" / "online"
 */
const char *sensor_state_str(sensor_state_t s);

#endif /* SENSORS_H */
