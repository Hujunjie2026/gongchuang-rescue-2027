/**
 * @file sensors.c
 * @brief imu / tof 两个传感器任务的实现，接口说明见 sensors.h。
 *
 * 两个任务结构相同：离线 → 每 SENSOR_RETRY_MS 尝试识别 + 配置 → (tof 等模式生效) → 在线按周期读取；
 * 在线时连续 SENSOR_FAIL_LIMIT 次失败回到离线。数据和统计在一把互斥锁下发布。
 */
#include "sensors.h"
#include "sample_log.h"

#include <string.h>

#include "bmi323.h"
#include "cmsis_os.h"
#include "log.h"
#include "main.h"
#include "safety_task.h"
#include "sen0628.h"
#include "time_us.h"

/** IMU 加速度量程：±8 g（代码 2）。冲击检测要余量，±2 g 碰撞时会饱和 */
#define IMU_ACC_RANGE_CODE 2u
/** IMU 角速度量程：±1000 dps（代码 3）。小车原地转约 300 dps，碰撞时更大，留余量 */
#define IMU_GYR_RANGE_CODE 3u

/** 离线时有应答但读不出 8×8 帧，累计多少次才重新设 8×8 模式（设模式会让传感器重新初始化，T13-B） */
#define TOF_REINIT_AFTER 5u
/** 暂停时查询恢复请求的间隔（ms） */
#define SENSOR_PAUSE_POLL_MS 20u
/** 等 tof 任务停到安全点的上限（ms）：一次读最长约 1 s（应答超时） */
#define SENSOR_PAUSE_WAIT_MS 2000u
/** SEN0628 设模式后分段等待的步长（ms），每段向 safety 任务报到 */
#define TOF_SETTLE_STEP_MS 100u
/** 任务栈：log_printf 栈帧 + vsnprintf 约 1 KB，tof 另有 128 字节接收缓冲和 64 × 2 字节距离，取 2 KB */
#define SENSOR_STACK_BYTES (512u * 4u)

static osMutexId_t data_lock;
static const osMutexAttr_t data_lock_attr = {.name = "sensors", .attr_bits = osMutexPrioInherit};

static imu_sample_t imu_pub;    /**< 最新 IMU 样本（锁内读写） */
static sensor_stats_t imu_st;   /**< IMU 统计（锁内读写） */
static tof_frame_t tof_pub;     /**< 最新点阵帧（锁内读写） */
static volatile bool tof_pause_req; /**< 命令行要求暂停 */
static volatile bool tof_paused;    /**< tof 任务已停在安全点 */
static sensor_stats_t tof_st;   /**< 点阵统计（锁内读写） */

// 优先级「中高」（system-design.md §10 sensors），比 vision_link（Normal）高一级；
// 两个任务绝大部分时间在等 I²C 或 osDelay，不会占住 CPU
static const osThreadAttr_t imu_attr = {
    .name = "imu",
    .stack_size = SENSOR_STACK_BYTES,
    .priority = osPriorityAboveNormal,
};
static const osThreadAttr_t tof_attr = {
    .name = "tof",
    .stack_size = SENSOR_STACK_BYTES,
    .priority = osPriorityAboveNormal,
};

const char *sensor_state_str(sensor_state_t s)
{
    switch (s)
    {
    case SENSOR_ONLINE:
        return "online";
    case SENSOR_SETTLING:
        return "settling";
    default:
        return "offline";
    }
}

/**
 * @brief 在锁内改状态。
 * @param st 统计
 * @param s  新状态
 */
static void set_state(sensor_stats_t *st, sensor_state_t s)
{
    osMutexAcquire(data_lock, osWaitForever);
    st->state = s;
    if (s == SENSOR_ONLINE)
    {
        st->onlines++;
    }
    osMutexRelease(data_lock);
}

/**
 * @brief 在锁内累加一个计数器。
 * @param p 计数器地址（imu_st / tof_st 的成员）
 */
static void count(uint32_t *p)
{
    osMutexAcquire(data_lock, osWaitForever);
    (*p)++;
    osMutexRelease(data_lock);
}

/**
 * @brief 在锁内记一次成功读取的耗时和是否重复。
 * @param st  统计
 * @param us  耗时（µs）
 * @param dup 是否和上一次相同
 *
 * 调用方已持锁。
 */
static void note_read(sensor_stats_t *st, uint32_t us, bool dup)
{
    st->samples++;
    st->read_us = us;
    if (us > st->read_us_max)
    {
        st->read_us_max = us;
    }
    if (dup)
    {
        st->dups++;
    }
}

/**
 * @brief tof 任务的安全点：有暂停请求就停在这里（不碰总线），直到恢复。
 *
 * 只在 tof 任务里、两次 I²C 事务之间调用。
 */
static void tof_pause_point(void)
{
    while (tof_pause_req)
    {
        tof_paused = true;
        safety_wdg_checkin(WDG_TASK_TOF);
        osDelay(SENSOR_PAUSE_POLL_MS);
    }
    tof_paused = false;
}

/**
 * @brief 离线重试前等待：前 SENSOR_BACKOFF_AFTER 次等 SENSOR_RETRY_MS，之后等 SENSOR_RETRY_SLOW_MS；分段等、每段向 safety 报到。
 * @param task  看门狗里的任务编号
 * @param tries 连续失败次数（含这一次），≥ 1
 */
static void retry_wait(wdg_task_t task, uint32_t tries)
{
    uint32_t ms = (tries < SENSOR_BACKOFF_AFTER) ? SENSOR_RETRY_MS : SENSOR_RETRY_SLOW_MS;
    // 每段 SENSOR_RETRY_MS，比看门狗时限（imu 1 s、tof 2 s）短
    for (uint32_t w = 0; w < ms; w += SENSOR_RETRY_MS)
    {
        // tof 在等待中也响应 `tof probe` 的暂停请求（否则最长要等 10 s）
        if (task == WDG_TASK_TOF)
        {
            tof_pause_point();
        }
        safety_wdg_checkin(task);
        osDelay(SENSOR_RETRY_MS);
    }
}

/**
 * @brief imu 任务：识别 + 配置 BMI323，之后 100 Hz 读取。
 * @param argument 未用
 *
 * 永不返回。
 */
static void imu_task(void *argument)
{
    (void)argument;
    bool logged_offline = false;
    uint32_t tries = 0;

    for (;;)
    {
        // 离线：识别 + 配置，失败就过一会儿再试（传感器可能还没上电，不是致命错误）
        safety_wdg_checkin(WDG_TASK_IMU);
        bmi323_id_t id = {0};
        count(&imu_st.init_tries);
        i2c_bus_result_t r = bmi323_probe(&id);
        if (r == I2C_BUS_OK)
        {
            r = bmi323_configure(IMU_ACC_RANGE_CODE, IMU_GYR_RANGE_CODE);
        }
        if (r != I2C_BUS_OK)
        {
            // 只在第一次失败时打印，重试过程中不刷屏
            if (!logged_offline)
            {
                log_printf("[imu] BMI323 not ready (%s), retrying every %u ms (every %u s after %u tries)\r\n",
                           i2c_bus_result_str(r), (unsigned)SENSOR_RETRY_MS, (unsigned)(SENSOR_RETRY_SLOW_MS / 1000u),
                           (unsigned)SENSOR_BACKOFF_AFTER);
                logged_offline = true;
            }
            retry_wait(WDG_TASK_IMU, ++tries);
            continue;
        }
        tries = 0;
        log_printf("[imu] BMI323 online: pid=0x%04X fw=0x%04X, +-8 g, +-1000 dps, %u Hz\r\n", id.pid, id.fw,
                   (unsigned)(1000u / IMU_PERIOD_MS));
        logged_offline = false;
        set_state(&imu_st, SENSOR_ONLINE);

        // 在线：按周期读取；连续失败到上限就回离线
        bmi323_raw_t prev = {0};
        bool have_prev = false; // 每次重新配置后，从第一笔成功读取建立比较基准。
        uint32_t fails = 0;
        uint32_t next = osKernelGetTickCount();
        while (fails < SENSOR_FAIL_LIMIT)
        {
            safety_wdg_checkin(WDG_TASK_IMU);
            next += IMU_PERIOD_MS;
            bmi323_raw_t raw;
            uint32_t t0 = time_us();
            r = bmi323_read6(&raw);
            uint32_t t1 = time_us();
            if (r == I2C_BUS_OK)
            {
                _Static_assert(sizeof raw == 12, "BMI raw XYZ layout");
                sample_log_capture(SAMPLE_BMI, t1, &raw, sizeof raw);
                fails = 0;
                // 只比较本次上线后连续读到的六轴值，相同值也可能来自两次独立采样。
                bool dup = have_prev && memcmp(&raw, &prev, sizeof raw) == 0;
                prev = raw;
                have_prev = true;
                osMutexAcquire(data_lock, osWaitForever);
                imu_pub.seq++;
                imu_pub.t_us = t1;
                for (int i = 0; i < 3; i++)
                {
                    imu_pub.acc_mg[i] = bmi323_acc_mg(raw.acc[i], IMU_ACC_RANGE_CODE);
                    imu_pub.gyr_mdps[i] = bmi323_gyr_mdps(raw.gyr[i], IMU_GYR_RANGE_CODE);
                }
                note_read(&imu_st, t1 - t0, dup);
                osMutexRelease(data_lock);
            }
            else
            {
                fails++;
                count(&imu_st.errors);
            }
            // 固定节拍；落后（例如总线恢复耗时）就从现在重新排，不补读
            int32_t wait = (int32_t)(next - osKernelGetTickCount());
            if (wait > 0)
            {
                osDelay((uint32_t)wait);
            }
            else
            {
                next = osKernelGetTickCount();
            }
        }
        log_printf("[imu] BMI323 lost (%u errors in a row, last %s), retrying\r\n",
                   (unsigned)SENSOR_FAIL_LIMIT, i2c_bus_result_str(r));
        logged_offline = true;
        set_state(&imu_st, SENSOR_OFFLINE);
        osDelay(SENSOR_RETRY_MS);
    }
}

/**
 * @brief 发布一帧点阵数据（锁内），统计耗时和重复帧。
 * @param mm 64 个距离
 * @param t0 开始读的时刻（µs）
 * @param t1 读完的时刻（µs）
 *
 * 只在 tof 任务里调用。
 */
static void tof_publish(const uint16_t mm[SEN0628_ZONES_8X8], uint32_t t0, uint32_t t1)
{
    osMutexAcquire(data_lock, osWaitForever);
    // 64 个测点全部不变才算重复帧（真实测距每帧都有毫米级抖动）
    bool dup = tof_pub.seq > 0u && memcmp(mm, tof_pub.mm, sizeof tof_pub.mm) == 0;
    memcpy(tof_pub.mm, mm, sizeof tof_pub.mm);
    tof_pub.seq++;
    tof_pub.t_us = t1;
    note_read(&tof_st, t1 - t0, dup);
    osMutexRelease(data_lock);
    // 首次成功读及后续读共用此入口。
    sample_log_capture(SAMPLE_TOF, t1, mm, sizeof tof_pub.mm);
}

/**
 * @brief tof 任务：先直接读，读不到 8×8 帧才设 8×8 模式，之后约 15 Hz 读取。
 * @param argument 未用
 *
 * 为什么不是每次上线都先设模式（2026-10-28 实测，T13-B）：每发一次设模式，RP2040 都要重新初始化 VL53L7CX，
 * 之后一段时间读数会超时；原来的做法是「掉线 → 设模式 → 又超时 → 又掉线」，循环不止。传感器一直在 8×8 模式时
 * 直接读是 100% 成功的。所以离线时先读：成功就直接上线；包错、超时、长度不是 8×8 的帧累计 TOF_REINIT_AFTER 次
 * 才设一次模式；没应答（NACK）说明不在线，只等待重试。
 * 永不返回。
 */
static void tof_task(void *argument)
{
    (void)argument;
    static uint16_t mm[SEN0628_ZONES_8X8]; // 放静态区，省任务栈；只有本任务访问
    bool logged_offline = false;
    uint32_t tries = 0;
    uint32_t read_fails = 0;

    for (;;)
    {
        // 离线：先直接读一帧
        tof_pause_point();
        safety_wdg_checkin(WDG_TASK_TOF);
        count(&tof_st.init_tries);
        uint32_t t0 = time_us();
        i2c_bus_result_t r = sen0628_read_8x8(mm);
        uint32_t t1 = time_us();
        if (r != I2C_BUS_OK)
        {
            // 有应答但读不出 8×8 帧：累计到一定次数才设模式（设模式会让传感器重新初始化，不能频繁发）
            if (r != I2C_BUS_NACK && ++read_fails >= TOF_REINIT_AFTER)
            {
                read_fails = 0;
                if (sen0628_set_8x8() == I2C_BUS_OK)
                {
                    // 设模式成功后等它生效（库 setRangingMode 成功后等 5 s）；5 s 超过看门狗时限，分段等、每段报到
                    set_state(&tof_st, SENSOR_SETTLING);
                    for (uint32_t w = 0; w < SEN0628_MODE_SETTLE_MS; w += TOF_SETTLE_STEP_MS)
                    {
                        tof_pause_point();
                        safety_wdg_checkin(WDG_TASK_TOF);
                        osDelay(TOF_SETTLE_STEP_MS);
                    }
                    set_state(&tof_st, SENSOR_OFFLINE);
                    continue; // 回到开头再读
                }
            }
            // 只在第一次失败时打印，重试过程中不刷屏
            if (!logged_offline)
            {
                log_printf("[tof] SEN0628 not ready (%s), retrying every %u ms (every %u s after %u tries)\r\n",
                           i2c_bus_result_str(r), (unsigned)SENSOR_RETRY_MS, (unsigned)(SENSOR_RETRY_SLOW_MS / 1000u),
                           (unsigned)SENSOR_BACKOFF_AFTER);
                logged_offline = true;
            }
            retry_wait(WDG_TASK_TOF, ++tries);
            continue;
        }
        tries = 0;
        read_fails = 0;
        tof_publish(mm, t0, t1);
        log_printf("[tof] SEN0628 online: 8x8, every %u ms\r\n", (unsigned)TOF_PERIOD_MS);
        logged_offline = false;
        set_state(&tof_st, SENSOR_ONLINE);

        // 在线：按周期读取；连续失败到上限回到离线
        uint32_t fails = 0;
        uint32_t next = osKernelGetTickCount();
        while (fails < SENSOR_FAIL_LIMIT)
        {
            tof_pause_point();
            safety_wdg_checkin(WDG_TASK_TOF);
            next += TOF_PERIOD_MS;
            t0 = time_us();
            r = sen0628_read_8x8(mm);
            t1 = time_us();
            if (r == I2C_BUS_OK)
            {
                fails = 0;
                tof_publish(mm, t0, t1);
            }
            else
            {
                fails++;
                count(&tof_st.errors);
            }
            // 固定节拍；落后就从现在重新排，不补读
            int32_t wait = (int32_t)(next - osKernelGetTickCount());
            if (wait > 0)
            {
                osDelay((uint32_t)wait);
            }
            else
            {
                next = osKernelGetTickCount();
            }
        }
        log_printf("[tof] SEN0628 lost (%u errors in a row, last %s), retrying\r\n",
                   (unsigned)SENSOR_FAIL_LIMIT, i2c_bus_result_str(r));
        logged_offline = true;
        set_state(&tof_st, SENSOR_OFFLINE);
        retry_wait(WDG_TASK_TOF, 1);
    }
}

void sensors_start(void)
{
    data_lock = osMutexNew(&data_lock_attr);
    if (data_lock == NULL || osThreadNew(imu_task, NULL, &imu_attr) == NULL ||
        osThreadNew(tof_task, NULL, &tof_attr) == NULL)
    {
        Error_Handler();
    }
}

bool imu_get(imu_sample_t *out)
{
    osMutexAcquire(data_lock, osWaitForever);
    *out = imu_pub;
    osMutexRelease(data_lock);
    return out->seq > 0u;
}

bool tof_get(tof_frame_t *out)
{
    osMutexAcquire(data_lock, osWaitForever);
    *out = tof_pub;
    osMutexRelease(data_lock);
    return out->seq > 0u;
}

void imu_get_stats(sensor_stats_t *out)
{
    osMutexAcquire(data_lock, osWaitForever);
    *out = imu_st;
    osMutexRelease(data_lock);
}

void tof_get_stats(sensor_stats_t *out)
{
    osMutexAcquire(data_lock, osWaitForever);
    *out = tof_st;
    osMutexRelease(data_lock);
}

bool tof_pause(bool on)
{
    if (!on)
    {
        tof_pause_req = false;
        return true;
    }
    // 先请求，再等任务停到安全点（它可能正在一次最长约 1 s 的读取里）
    tof_pause_req = true;
    for (uint32_t w = 0; !tof_paused && w < SENSOR_PAUSE_WAIT_MS; w += SENSOR_PAUSE_POLL_MS)
    {
        osDelay(SENSOR_PAUSE_POLL_MS);
    }
    return tof_paused;
}
