/**
 * @file nrf_diag.c
 * @brief 主动广播调度，带宽预算见 Docs/protocols/nrf-link.md §3.1。
 */
#include "nrf_diag.h"

#include <string.h>

#include "encoder.h"
#include "dts_task.h"
#include "route_test.h"
#include "sample_log.h"
#include "safety_task.h"
#include "sensors.h"
#include "time_us.h"

enum { DIAG_IMU_MASK = 1u, DIAG_TOF_MASK = 2u, DIAG_ROW_WIDTH = 8u,
       DIAG_SLOT_MS = 2u, DIAG_MAX_FRAME_MS = 250u, DIAG_FRESH_PERIODS = 3u };
enum { IMU, TOF, ENC, DTS, ROUTE, HEALTH, WDG, STREAM_COUNT };
/** 两种模式共用固定上限；点阵每张占八包。单位 ms，见协议 §3.1。 */
static const uint16_t periods_ms[STREAM_COUNT] = {50, 500, 100, 100, 200, 1000, 1000};
_Static_assert(WDG_TASK_COUNT == NRF_DIAG_WDG_SLOTS, "watchdog wire slot count");
_Static_assert(SEN0628_ZONES_8X8 == DIAG_ROW_WIDTH * DIAG_ROW_WIDTH, "wire grid size");

/** 任务私有的发送进度；链路重开时丢弃残帧。 */
static struct {
    bool started;
    uint8_t cursor, rows_left;
    uint32_t next_slot_ms, due_ms[STREAM_COUNT], imu_seq, frame_start_ms;
    tof_frame_t frame;
} sub;

void nrf_diag_reset(void)
{
    memset(&sub, 0, sizeof sub);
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
    case ROUTE:
    {
        route_status_t s = route_test_status();
        out->id = NRF_MSG_TLM_ROUTE;
        out->u.route_status.t_ms = s.sample_ms;
        out->u.route_status.run_id = s.run_id;
        out->u.route_status.archive_id = s.archive_id;
        out->u.route_status.phase = s.phase;
        out->u.route_status.reason = s.reason;
        out->u.route_status.flags = s.flags;
        out->u.route_status.archive_flags = s.archive_flags;
        out->u.route_status.media_state = sample_log_media_state(); // 只读快照，不探卡。
        return true;
    }
    case DTS:
        out->id = NRF_MSG_TLM_DTS;
        out->u.dts.t_ms = dts_snapshot_mm(out->u.dts.mm);
        return true;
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
bool nrf_diag_next(uint32_t now_ms, nrf_msg_t *out)
{
    if (!out)
        return false;
    if (!sub.started)
    {
        // 用当前 tick 建立基准，包括首次调度恰逢计数器回绕的情形。
        sub.started = true;
        sub.next_slot_ms = now_ms;
        for (unsigned i = 0; i < STREAM_COUNT; ++i)
            sub.due_ms[i] = now_ms;
    }
    // 同一时隙内即使 IRQ 多次唤醒也只发一包。
    if ((int32_t)(now_ms - sub.next_slot_ms) < 0)
        return false;
    // 长期阻塞后放弃剩余行，优先交付新帧。
    if (sub.rows_left && now_ms - sub.frame_start_ms >= DIAG_MAX_FRAME_MS)
        sub.rows_left = 0;
    for (unsigned n = 0; n < STREAM_COUNT; n++)
    {
        unsigned i = (sub.cursor + n) % STREAM_COUNT;
        if (i != TOF || !sub.rows_left)
        {
            // 从最近的到期相位跨到将来；漏掉的传感器周期不堆成突发重发。
            int32_t late = (int32_t)(now_ms - sub.due_ms[i]);
            if (late < 0)
                continue;
            uint32_t period = periods_ms[i];
            sub.due_ms[i] = now_ms + period - (uint32_t)late % period;
        }
        // 优先顺序从上次成功的流之后开始，即使点阵每行随时就绪也不会饿死其他流。
        if (make_packet(i, now_ms, out))
        {
            sub.cursor = (uint8_t)((i + 1u) % STREAM_COUNT);
            sub.next_slot_ms = now_ms + DIAG_SLOT_MS;
            return true;
        }
    }
    return false;
}
