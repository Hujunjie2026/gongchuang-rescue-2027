/**
 * @file sensors.c
 * @brief imu / tof 两个传感器任务的实现，接口说明见 sensors.h。
 *
 * 两个任务结构相同：离线 → 每 SENSOR_RETRY_MS 尝试识别 + 配置 → (tof 等模式生效) → 在线按周期读取；
 * 在线时连续 SENSOR_FAIL_LIMIT 次失败回到离线。数据和统计在一把互斥锁下发布。
 */
#include "sensors.h"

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

/** SEN0628 设模式后分段等待的步长（ms），每段向 safety 任务报到 */
#define TOF_SETTLE_STEP_MS 100u
/** 任务栈：log_printf 栈帧 + vsnprintf 约 1 KB，tof 另有 128 字节接收缓冲和 64 × 2 字节距离，取 2 KB */
#define SENSOR_STACK_BYTES (512u * 4u)

static osMutexId_t data_lock;
static const osMutexAttr_t data_lock_attr = {.name = "sensors", .attr_bits = osMutexPrioInherit};

static imu_sample_t imu_pub;    /**< 最新 IMU 样本（锁内读写） */
static sensor_stats_t imu_st;   /**< IMU 统计（锁内读写） */
static tof_frame_t tof_pub;     /**< 最新点阵帧（锁内读写） */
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
    bmi323_raw_t prev = {0};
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
                fails = 0;
                // 6 个轴全部不变才算重复：静止时噪声也会让最低位跳动，真正一样说明板载 MCU 没刷新
                bool dup = memcmp(&raw, &prev, sizeof raw) == 0;
                prev = raw;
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
 * @brief tof 任务：设 8×8 模式、等生效，之后约 15 Hz 读取。
 * @param argument 未用
 *
 * 永不返回。
 */
static void tof_task(void *argument)
{
    (void)argument;
    static uint16_t mm[SEN0628_ZONES_8X8]; // 放静态区，省任务栈；只有本任务访问
    bool logged_offline = false;
    uint32_t tries = 0;

    for (;;)
    {
        // 离线：在线检测 + 设模式；失败就过一会儿再试
        safety_wdg_checkin(WDG_TASK_TOF);
        count(&tof_st.init_tries);
        // 直接发设模式命令：没应答返回 NACK；总线卡住时 i2c_bus 会做 9 时钟恢复（只探测地址的话不会恢复）
        i2c_bus_result_t r = sen0628_set_8x8();
        if (r != I2C_BUS_OK)
        {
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
        // 模式设置成功后等它生效（库 setRangingMode 成功后等 5 s）
        set_state(&tof_st, SENSOR_SETTLING);
        // 5 s 超过看门狗时限，分段等、每段报到
        for (uint32_t w = 0; w < SEN0628_MODE_SETTLE_MS; w += TOF_SETTLE_STEP_MS)
        {
            safety_wdg_checkin(WDG_TASK_TOF);
            osDelay(TOF_SETTLE_STEP_MS);
        }
        log_printf("[tof] SEN0628 online: 8x8, every %u ms\r\n", (unsigned)TOF_PERIOD_MS);
        logged_offline = false;
        set_state(&tof_st, SENSOR_ONLINE);

        // 在线：按周期读取
        uint32_t fails = 0;
        uint32_t next = osKernelGetTickCount();
        while (fails < SENSOR_FAIL_LIMIT)
        {
            safety_wdg_checkin(WDG_TASK_TOF);
            next += TOF_PERIOD_MS;
            uint32_t t0 = time_us();
            r = sen0628_read_8x8(mm);
            uint32_t t1 = time_us();
            if (r == I2C_BUS_OK)
            {
                fails = 0;
                osMutexAcquire(data_lock, osWaitForever);
                // 64 个测点全部不变才算重复帧（真实测距每帧都有毫米级抖动）
                bool dup = tof_pub.seq > 0u && memcmp(mm, tof_pub.mm, sizeof mm) == 0;
                memcpy(tof_pub.mm, mm, sizeof mm);
                tof_pub.seq++;
                tof_pub.t_us = t1;
                note_read(&tof_st, t1 - t0, dup);
                osMutexRelease(data_lock);
            }
            else
            {
                fails++;
                count(&tof_st.errors);
            }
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
        osDelay(SENSOR_RETRY_MS);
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
