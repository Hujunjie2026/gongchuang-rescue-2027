/**
 * @file nrf_diag.c
 * @brief 单次/连续诊断调度；依据 Docs/protocols/nrf-link.md 的 v0.4 字段、租约和带宽预算。
 */
#include "nrf_diag.h"

#include <string.h>

#include "encoder.h"
#include "safety_task.h"
#include "sensors.h"
#include "time_us.h"

enum {
    DIAG_IMU_MASK = 1u, DIAG_TOF_MASK = 2u, DIAG_ENC_MASK = 4u, DIAG_HEALTH_MASK = 8u,
    DIAG_ALL_MASK = 15u, DIAG_STOP = 0u, DIAG_SNAPSHOT = 4u, DIAG_LEASE_MS = 3000u,
    DIAG_ROW_WIDTH = 8u, DIAG_SLOT_MS = 2u, DIAG_MAX_FRAME_MS = 250u, DIAG_FRESH_PERIODS = 3u
};
enum { IMU, TOF, ENC, HEALTH, WDG, STREAM_COUNT };
static const uint8_t stream_masks[STREAM_COUNT] = {
    DIAG_IMU_MASK, DIAG_TOF_MASK, DIAG_ENC_MASK, DIAG_HEALTH_MASK, DIAG_HEALTH_MASK};
/** 单位 ms：每行一个档位，每列一个流；单张无数据时按点阵采样周期重试。 */
static const uint16_t periods_ms[][STREAM_COUNT] = {
    {100, 1000, 200, 1000, 1000}, {20, 200, 100, 1000, 1000},
    {IMU_PERIOD_MS, TOF_PERIOD_MS, 100, 1000, 1000}, {0, TOF_PERIOD_MS, 0, 0, 0}};
_Static_assert(WDG_TASK_COUNT == NRF_DIAG_WDG_SLOTS, "watchdog wire slot count");
_Static_assert(SEN0628_ZONES_8X8 == DIAG_ROW_WIDTH * DIAG_ROW_WIDTH, "wire grid size");

/** 任务私有的发送进度；调试租约和比赛固定流互斥，切换时不保留冻结行。 */
static struct {
    bool match_stream;
    uint8_t mask, profile, cursor, rows_left;
    uint32_t renewed_ms, next_slot_ms, due_ms[STREAM_COUNT], imu_seq, frame_start_ms;
    tof_frame_t frame;
} sub;

void nrf_diag_reset(void)
{
    memset(&sub, 0, sizeof sub);
}

bool nrf_diag_active(uint32_t now_ms)
{
    // 比赛流没有可续租的调试会话；若复位返回调试模式，不沿用比赛进度。
    if (sub.match_stream)
    {
        if (safety_mode() != MODE_MATCH)
            nrf_diag_reset();
        return false;
    }
    // 系统节拍无符号相减允许回绕；一旦看见比赛模式即销毁订阅。
    if (sub.mask && (safety_mode() != MODE_DEBUG || now_ms - sub.renewed_ms >= DIAG_LEASE_MS))
        nrf_diag_reset();
    return sub.mask != 0u;
}

/** @brief 从当前节拍开始新调度并清掉旧帧；now_ms 可回绕，限 telemetry 任务。 */
static void start_schedule(uint32_t now_ms)
{
    nrf_diag_reset();
    sub.next_slot_ms = now_ms;
    for (unsigned i = 0; i < STREAM_COUNT; i++)
        sub.due_ms[i] = now_ms;
}

bool nrf_diag_configure(uint8_t mask, uint8_t profile, uint32_t now_ms)
{
    // 拒绝非法组合，而不是静默截断位图；避免一次坏请求破坏或续租现有流。
    if (safety_mode() != MODE_DEBUG || mask > DIAG_ALL_MASK || profile > DIAG_SNAPSHOT ||
        ((profile == DIAG_STOP) != (mask == 0u)) || (profile == DIAG_SNAPSHOT && mask != DIAG_TOF_MASK))
        return false;

    // 单张请求代表新的动作；命令重发由协议层按命令序号去重。连续同档续租保留进行中的点阵。
    if (!nrf_diag_active(now_ms) || sub.mask != mask || sub.profile != profile || profile == DIAG_SNAPSHOT)
    {
        // 立即允许所有流首发；从当前时刻起算才能正确处理开机数周后的首次订阅。
        start_schedule(now_ms);
    }
    sub.mask = mask;
    sub.profile = profile;
    sub.renewed_ms = now_ms;
    return true;
}

/** @brief 已知年龄截到 0..65534 ms；65535 单独保留给未知。纯函数，可重入。 */
static uint16_t bounded_age(uint32_t age_ms)
{
    return age_ms >= UINT16_MAX ? UINT16_MAX - 1u : (uint16_t)age_ms;
}

/** @brief 取时戳 t_us 距现在的毫秒数（同一 32 位微秒时基，可跨一次回绕）；仅对在线样本使用。 */
static uint32_t sample_age(uint32_t t_us) { return (time_us() - t_us) / 1000u; }

/** @brief 读最近一个在线且三周期以内的新 IMU 样本。out 非空；成功时填一包，仅 telemetry 调用。 */
static bool imu_packet(nrf_msg_t *out)
{
    sensor_stats_t stats;
    imu_sample_t sample;
    // 读取线程发布的快照，不访问 I²C；采样断流时宁可不发，也不重复旧值。
    imu_get_stats(&stats);
    if (stats.state != SENSOR_ONLINE || !imu_get(&sample) || sample.seq == sub.imu_seq ||
        sample_age(sample.t_us) > DIAG_FRESH_PERIODS * IMU_PERIOD_MS)
        return false;
    sub.imu_seq = sample.seq;
    out->id = NRF_MSG_DIAG_IMU;
    out->u.diag_imu.t_us = sample.t_us;
    // BMI323 现配 ±8 g，因此 mg 值可直接存入有符号 16 位；角速度保留完整 32 位。
    for (unsigned i = 0; i < 3; i++)
    {
        out->u.diag_imu.acc_mg[i] = (int16_t)sample.acc_mg[i];
        out->u.diag_imu.gyr_mdps[i] = sample.gyr_mdps[i];
    }
    return true;
}

/** @brief 取冻结帧的下一行；now_ms 为系统节拍，out 非空，成功时填一行，仅 telemetry 调用。 */
static bool tof_packet(uint32_t now_ms, nrf_msg_t *out)
{
    // 只有需要从第一行开始时才取样，后续不允许新采样覆写未发完的矩阵。
    if (!sub.rows_left)
    {
        sensor_stats_t stats;
        uint32_t previous = sub.frame.seq;
        tof_get_stats(&stats);
        if (stats.state != SENSOR_ONLINE || !tof_get(&sub.frame) || previous == sub.frame.seq ||
            sample_age(sub.frame.t_us) > DIAG_FRESH_PERIODS * TOF_PERIOD_MS)
            return false;
        sub.rows_left = DIAG_ROW_WIDTH;
        sub.frame_start_ms = now_ms;
    }
    // 只传一行，保留后续时隙供上行应答及其他流使用。
    unsigned row = DIAG_ROW_WIDTH - sub.rows_left;
    out->id = NRF_MSG_DIAG_TOF_ROW;
    out->u.diag_tof_row.frame_seq = sub.frame.seq;
    out->u.diag_tof_row.row = (uint8_t)row;
    memcpy(out->u.diag_tof_row.mm, &sub.frame.mm[row * DIAG_ROW_WIDTH], sizeof out->u.diag_tof_row.mm);
    sub.rows_left--;
    return true;
}

/** @brief 读取当前健康快照，now_ms 为系统节拍，out 非空，在线位独立于年龄；仅 telemetry 调用。 */
static void health_packet(uint32_t now_ms, nrf_diag_health_t *out)
{
    sensor_stats_t si, st;
    imu_sample_t imu;
    tof_frame_t tof;
    imu_get_stats(&si);
    tof_get_stats(&st);
    // 离线时微秒时标可能已多次回绕，不能将陈旧样本解释成新样本。
    bool imu_online = si.state == SENSOR_ONLINE, tof_online = st.state == SENSOR_ONLINE;
    out->t_ms = now_ms;
    out->online = (imu_online ? DIAG_IMU_MASK : 0u) | (tof_online ? DIAG_TOF_MASK : 0u);
    out->imu_errors = si.errors;
    out->tof_errors = st.errors;
    out->imu_age_ms = imu_online && imu_get(&imu) ? bounded_age(sample_age(imu.t_us)) : UINT16_MAX;
    out->tof_age_ms = tof_online && tof_get(&tof) ? bounded_age(sample_age(tof.t_us)) : UINT16_MAX;
}

/** @brief 轮询一个已到期的流，index 为 0..STREAM_COUNT-1，now_ms 为系统节拍；仅 telemetry 调用。 */
static bool make_packet(unsigned index, uint32_t now_ms, nrf_msg_t *out)
{
    switch (index)
    {
    case IMU: return imu_packet(out);
    case TOF: return tof_packet(now_ms, out);
    case ENC:
    {
        // 只读两路累计值，不改变控制任务的增量游标。
        int32_t counts[MOTOR_COUNT];
        encoder_get_totals(counts);
        out->id = NRF_MSG_DIAG_ENC;
        out->u.diag_enc = (nrf_diag_enc_t){time_us(), counts[MOTOR_A], counts[MOTOR_B]};
        return true;
    }
    case HEALTH:
        out->id = NRF_MSG_DIAG_HEALTH;
        health_packet(now_ms, &out->u.diag_health);
        return true;
    default:
    {
        // 只查询监视器，不代任何任务报到或喂狗；UINT16_MAX 与真实年龄饱和值分开。
        uint32_t ages[WDG_TASK_COUNT];
        safety_wdg_ages(ages);
        out->id = NRF_MSG_DIAG_WDG;
        out->u.diag_wdg.t_ms = now_ms;
        for (unsigned i = 0; i < WDG_TASK_COUNT; i++)
            out->u.diag_wdg.ages_ms[i] = ages[i] == UINT32_MAX ? UINT16_MAX : bounded_age(ages[i]);
        return true;
    }
    }
}

/** @brief 按当前调度取一包；now_ms 为系统毫秒，out 非空；限 telemetry 任务调用。 */
static bool next_scheduled(uint32_t now_ms, nrf_msg_t *out)
{
    // 同一时隙内即使 IRQ 多次唤醒也只发一包。
    if ((int32_t)(now_ms - sub.next_slot_ms) < 0)
        return false;
    // 连续流遇长期阻塞时放弃残帧；单次请求保留原始完整快照直至租约结束。
    if (sub.rows_left && sub.profile != DIAG_SNAPSHOT && now_ms - sub.frame_start_ms >= DIAG_MAX_FRAME_MS)
        sub.rows_left = 0;
    for (unsigned n = 0; n < STREAM_COUNT; n++)
    {
        unsigned i = (sub.cursor + n) % STREAM_COUNT;
        if (!(sub.mask & stream_masks[i])) // 未订阅的传感器不产生读锁或数据复制。
            continue;
        if (i != TOF || !sub.rows_left)
        {
            // 从最近的到期相位跨到将来；漏掉的传感器周期不堆成突发重发。
            int32_t late = (int32_t)(now_ms - sub.due_ms[i]);
            if (late < 0)
                continue;
            uint32_t period = periods_ms[sub.profile - 1u][i];
            sub.due_ms[i] = now_ms + period - (uint32_t)late % period;
        }
        // 优先顺序从上次成功的流之后开始，即使点阵每行随时就绪也不会饿死其他流。
        if (make_packet(i, now_ms, out))
        {
            sub.cursor = (uint8_t)((i + 1u) % STREAM_COUNT);
            sub.next_slot_ms = now_ms + DIAG_SLOT_MS;
            if (sub.profile == DIAG_SNAPSHOT && !sub.rows_left)
                nrf_diag_reset();
            return true;
        }
    }
    return false;
}

bool nrf_diag_next(uint32_t now_ms, nrf_msg_t *out)
{
    return out && nrf_diag_active(now_ms) && next_scheduled(now_ms, out);
}

bool nrf_match_next(uint32_t now_ms, nrf_msg_t *out)
{
    // 比赛状态由本机锁决定；此入口不接收电脑的掩码、档位或续租。
    if (!out || safety_mode() != MODE_MATCH)
        return false;
    if (!sub.match_stream)
    {
        start_schedule(now_ms); // 丢弃入赛前的订阅、分片和截止时间
        sub.match_stream = true;
        sub.mask = DIAG_TOF_MASK | DIAG_ENC_MASK;
        sub.profile = 2u; // 固定用中档预算：点阵 200 ms/张，双编码器 100 ms/次
    }
    return next_scheduled(now_ms, out);
}
