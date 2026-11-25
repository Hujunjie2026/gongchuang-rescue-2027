/**
 * @file test_nrf_diag.c
 * @brief 以系统时钟和采样源为测试边界，验证诊断租约和分片。依据 Docs/protocols/nrf-link.md。
 */
#include "unity.h"
#include "nrf_diag.h"
#include "dts_task.h"
#include "route_test.h"
#include "sample_log.h"
#include "safety_task.h"
#include "sensors.h"
#include "encoder.h"
#include "time_us.h"

/** @brief 模拟已封存而尚未归档的一轮。 */
route_status_t route_test_status(void)
{
    return (route_status_t){.run_id = 17, .archive_id = 17, .phase = 4, .reason = 2, .flags = 3};
}
/** @brief 记录服务直接提供 TF 状态，无线读取不访问 SDIO。 */
static uint8_t media_state;
uint8_t sample_log_media_state(void) { return media_state; }
static run_mode_t mode;
static tof_frame_t laser;
static imu_sample_t imu;
static sensor_stats_t si, st;
static uint32_t tick_us;
/** @brief 模拟硬件微秒计数器；允许 32 位回绕。 */
uint32_t time_us(void) { return tick_us; }
/** @brief 返回模拟的最近一帧 IMU，序号 0 表示无数据。 */
bool imu_get(imu_sample_t *out) { *out = imu; return out->seq != 0; }
/** @brief 返回模拟的最近整张距离矩阵，序号 0 表示无数据。 */
bool tof_get(tof_frame_t *out) { *out = laser; return out->seq != 0; }
/** @brief 模拟 IMU 统计快照。 */
void imu_get_stats(sensor_stats_t *out) { *out = si; }
/** @brief 模拟点阵统计快照。 */
void tof_get_stats(sensor_stats_t *out) { *out = st; }
/** @brief 固定两路有符号累计计数，单位脉冲。 */
void encoder_get_totals(int32_t counts[MOTOR_COUNT]) { counts[MOTOR_A] = -13; counts[MOTOR_B] = 27; }
/** @brief 模拟三个边界：未监视、超量程和正常年龄（ms）。 */
void safety_wdg_ages(uint32_t age_ms[WDG_TASK_COUNT])
{
    for (unsigned i = 0; i < WDG_TASK_COUNT; i++)
        age_ms[i] = i == 0 ? UINT32_MAX : i == 1 ? 70000u : i;
}
/** @brief 替代硬件按键引起的运行模式变化；单线程主机测试。 */
run_mode_t safety_mode(void) { return mode; }

/** @brief 每个测试从调试模式、无订阅开始。 */
void setUp(void)
{
    mode = MODE_DEBUG;
    media_state = SAMPLE_MEDIA_ABSENT;
    nrf_diag_reset();
    imu = (imu_sample_t){0};
    laser = (tof_frame_t){0};
    si = st = (sensor_stats_t){.state = SENSOR_ONLINE};
    tick_us = 0;
}
/** @brief 没有动态资源。 */
void tearDown(void) {}

/** @brief 替代三向缓存读取，刻意让左路失效，保留实际从零起算的时标。 */
uint32_t dts_snapshot_mm(uint16_t mm[3])
{
    mm[0] = 450;
    mm[1] = UINT16_MAX;
    mm[2] = 1200;
    return tick_us / 1000u;
}

/** @brief 模拟 2 s 满载，真实量程、健康、每档预算和帧的完整性在黑盒输出上验证。 */
static void test_autonomous_stream_budget(void)
{
    unsigned imu_n = 0, enc_n = 0, grids = 0, health_n = 0, wdg_n = 0, row = 0;
    uint32_t frame = 0;
    nrf_msg_t msg;
    unsigned dts_n = 0, route_n = 0;
    for (unsigned t = 0; t < 2000; t++)
    {
        // 假传感器按板端的采样频率更新，不随测试的调度轮询次数提速。
        tick_us = t * 1000u;
        if (!(t % IMU_PERIOD_MS))
        {
            imu.seq++;
            imu.t_us = tick_us;
            imu.acc_mg[0] = -7999;
            imu.gyr_mdps[2] = -212345;
        }
        if (!(t % TOF_PERIOD_MS))
        {
            laser.seq++;
            laser.t_us = tick_us;
        }
        // 途中 KEY0 锁存，调度继续，仅由车端时钟控制。
        if (t == 1000)
            mode = MODE_MATCH;
        if (!nrf_diag_next(t, &msg))
            continue;
        TEST_ASSERT_FALSE(nrf_diag_next(t, &msg));
        switch (msg.id)
        {
        case NRF_MSG_DIAG_IMU:
            imu_n++;
            TEST_ASSERT_EQUAL_INT16(-7999, msg.u.diag_imu.acc_mg[0]);
            TEST_ASSERT_EQUAL_INT32(-212345, msg.u.diag_imu.gyr_mdps[2]);
            break;
        case NRF_MSG_DIAG_TOF_ROW:
            if (!row)
                frame = msg.u.diag_tof_row.frame_seq;
            TEST_ASSERT_EQUAL_UINT32(frame, msg.u.diag_tof_row.frame_seq);
            TEST_ASSERT_EQUAL_UINT8(row, msg.u.diag_tof_row.row);
            row = (row + 1u) % 8u;
            grids += row == 0;
            break;
        case NRF_MSG_TLM_ROUTE:
            ++route_n;
            TEST_ASSERT_EQUAL_UINT32(17, msg.u.route_status.archive_id);
            TEST_ASSERT_EQUAL_UINT8(4, msg.u.route_status.phase);
            TEST_ASSERT_EQUAL_UINT8(2, msg.u.route_status.reason);
            TEST_ASSERT_EQUAL_UINT8(1, msg.u.route_status.media_state);
            break;
        case NRF_MSG_TLM_DTS:
            dts_n++;
            TEST_ASSERT_EQUAL_UINT16(450, msg.u.dts.mm[0]);
            TEST_ASSERT_EQUAL_UINT16(UINT16_MAX, msg.u.dts.mm[1]);
            TEST_ASSERT_EQUAL_UINT16(1200, msg.u.dts.mm[2]);
            break;
        case NRF_MSG_DIAG_ENC:
            enc_n++;
            TEST_ASSERT_EQUAL_INT32(-13, msg.u.diag_enc.count_a);
            TEST_ASSERT_EQUAL_INT32(27, msg.u.diag_enc.count_b);
            break;
        case NRF_MSG_DIAG_HEALTH:
            health_n++;
            TEST_ASSERT_EQUAL_UINT8(3, msg.u.diag_health.online);
            break;
        case NRF_MSG_DIAG_WDG:
            wdg_n++;
            TEST_ASSERT_EQUAL_UINT16(UINT16_MAX, msg.u.diag_wdg.ages_ms[0]);
            TEST_ASSERT_EQUAL_UINT16(UINT16_MAX - 1u, msg.u.diag_wdg.ages_ms[1]);
            TEST_ASSERT_EQUAL_UINT16(2, msg.u.diag_wdg.ages_ms[2]);
            break;
        default: TEST_FAIL_MESSAGE("unexpected stream");
        }
    }
    TEST_ASSERT_EQUAL(40, imu_n);
    TEST_ASSERT_EQUAL(4, grids);
    TEST_ASSERT_EQUAL(10, route_n);
    TEST_ASSERT_EQUAL(20, dts_n);
    TEST_ASSERT_EQUAL(20, enc_n);
    TEST_ASSERT_EQUAL(2, health_n);
    TEST_ASSERT_EQUAL(2, wdg_n);
}

/** @brief 过时/离线样本不广播；启动恰逢 tick 回绕时健康、DTS 和编码器继续下行。 */
static void test_stale_and_wrap(void)
{
    nrf_msg_t msg;
    tick_us = 1000000;
    imu.seq = laser.seq = 1;
    st.state = SENSOR_OFFLINE;
    unsigned health = 0, enc = 0, dts = 0;
    for (uint32_t offset = 0; offset < 200; offset++)
    {
        if (!nrf_diag_next(UINT32_MAX - 50u + offset, &msg))
            continue;
        TEST_ASSERT_NOT_EQUAL(NRF_MSG_DIAG_TOF_ROW, msg.id);
        TEST_ASSERT_NOT_EQUAL(NRF_MSG_DIAG_IMU, msg.id);
        if (msg.id == NRF_MSG_DIAG_HEALTH)
        {
            ++health;
            TEST_ASSERT_EQUAL_UINT16(UINT16_MAX, msg.u.diag_health.tof_age_ms);
        }
        enc += msg.id == NRF_MSG_DIAG_ENC;
        dts += msg.id == NRF_MSG_TLM_DTS;
    }
    TEST_ASSERT_EQUAL(1, health);
    TEST_ASSERT_EQUAL(2, enc);
    TEST_ASSERT_EQUAL(2, dts);
}

/** @brief 记录服务的十种 TF 状态全部通过同一个自发包传递，无需查询或探卡。 */
static void test_all_media_states(void)
{
    nrf_msg_t msg;
    for (unsigned state = SAMPLE_MEDIA_UNKNOWN; state <= SAMPLE_MEDIA_BACKPRESSURE; ++state)
    {
        media_state = (uint8_t)state;
        bool reported = false;
        for (unsigned dt = 0; dt < 200; ++dt)
        {
            if (nrf_diag_next(state * 200u + dt, &msg) && msg.id == NRF_MSG_TLM_ROUTE)
            {
                TEST_ASSERT_EQUAL_UINT8(state, msg.u.route_status.media_state);
                TEST_ASSERT_EQUAL_UINT32(17, msg.u.route_status.run_id);
                reported = true;
            }
        }
        TEST_ASSERT_TRUE(reported);
    }
}

/** @brief 运行固定预算与回绕测试。 */
int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_autonomous_stream_budget);
    RUN_TEST(test_stale_and_wrap);
    RUN_TEST(test_all_media_states);
    return UNITY_END();
}
