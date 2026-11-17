/**
 * @file test_nrf_diag.c
 * @brief 以系统时钟和采样源为测试边界，验证诊断租约和分片。依据 Docs/protocols/nrf-link.md。
 */
#include "unity.h"
#include "nrf_diag.h"
#include "safety_task.h"
#include "sensors.h"
#include "encoder.h"
#include "time_us.h"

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
    nrf_diag_reset();
    imu = (imu_sample_t){0};
    laser = (tof_frame_t){0};
    si = st = (sensor_stats_t){.state = SENSOR_ONLINE};
    tick_us = 0;
}
/** @brief 没有动态资源。 */
void tearDown(void) {}

/** @brief 订阅跨 32 位时钟回绕，非法续租不应延长旧租期。 */
static void test_lease_wrap_and_bad_request(void)
{
    TEST_ASSERT_TRUE(nrf_diag_configure(1, 1, UINT32_MAX - 99u));
    TEST_ASSERT_TRUE(nrf_diag_active(2899u));
    TEST_ASSERT_FALSE(nrf_diag_configure(1, 4, 2899u));
    TEST_ASSERT_FALSE(nrf_diag_active(2900u));
}

/** @brief 采样源在首行后被替换，单张仍需全部来自同一帧，发完自行停止。 */
static void test_single_frozen_grid(void)
{
    nrf_msg_t msg;
    laser.seq = 10;
    for (unsigned i = 0; i < SEN0628_ZONES_8X8; i++)
        laser.mm[i] = 1000u + i;
    TEST_ASSERT_TRUE(nrf_diag_configure(2, 4, 0));
    for (unsigned row = 0; row < 8; row++)
    {
        TEST_ASSERT_TRUE(nrf_diag_next(row * 2, &msg));
        TEST_ASSERT_EQUAL(NRF_MSG_DIAG_TOF_ROW, msg.id);
        TEST_ASSERT_EQUAL_UINT32(10, msg.u.diag_tof_row.frame_seq);
        TEST_ASSERT_EQUAL(row, msg.u.diag_tof_row.row);
        for (unsigned col = 0; col < 8; col++)
            TEST_ASSERT_EQUAL(1000u + 8 * row + col, msg.u.diag_tof_row.mm[col]);
        laser = (tof_frame_t){.seq = 11};
    }
    TEST_ASSERT_FALSE(nrf_diag_active(16));
}

/** @brief 模拟 2 s 满载，真实量程、健康、每档预算和帧的完整性在黑盒输出上验证。 */
static void test_high_profile_budget_and_fairness(void)
{
    unsigned imu_n = 0, enc_n = 0, grids = 0, health_n = 0, wdg_n = 0, row = 0;
    uint32_t frame = 0;
    nrf_msg_t msg;
    TEST_ASSERT_TRUE(nrf_diag_configure(15, 3, 0));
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
        // 订阅续期时若恰在发某一行，后续行仍应接着原帧，预算周期也不应被重启。
        if (t == 1330)
            TEST_ASSERT_TRUE(nrf_diag_configure(15, 3, t));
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
    TEST_ASSERT_EQUAL(200, imu_n);
    TEST_ASSERT_TRUE(grids >= 30 && grids <= 31);
    TEST_ASSERT_EQUAL(20, enc_n);
    TEST_ASSERT_EQUAL(2, health_n);
    TEST_ASSERT_EQUAL(2, wdg_n);
}

/** @brief 模拟无线阻塞后恢复：连续模式丢旧帧而单张模式保持冻结；比赛模式销毁会话。 */
static void test_congestion_and_mode_change(void)
{
    nrf_msg_t msg;
    for (unsigned profile = 3; profile <= 4; profile++)
    {
        laser.seq = 20;
        laser.t_us = tick_us = 0;
        TEST_ASSERT_TRUE(nrf_diag_configure(2, profile, 0));
        TEST_ASSERT_TRUE(nrf_diag_next(0, &msg));
        laser.seq = 21;
        laser.t_us = tick_us = 700000;
        TEST_ASSERT_TRUE(nrf_diag_next(700, &msg));
        TEST_ASSERT_EQUAL(profile == 4 ? 20 : 21, msg.u.diag_tof_row.frame_seq);
        TEST_ASSERT_EQUAL(profile == 4 ? 1 : 0, msg.u.diag_tof_row.row);
        mode = MODE_MATCH;
        TEST_ASSERT_FALSE(nrf_diag_next(702, &msg));
        TEST_ASSERT_FALSE(nrf_diag_configure(2, profile, 702));
        mode = MODE_DEBUG;
        TEST_ASSERT_FALSE(nrf_diag_active(703));
    }
}

/** @brief 在线但旧的样本及离线后的存量样本不能当新数据，健康包仍解释无数据的原因。 */
static void test_stale_and_offline(void)
{
    nrf_msg_t msg;
    tick_us = 1000000;
    imu.seq = laser.seq = 1;
    st.state = SENSOR_OFFLINE;
    si.errors = 6;
    st.errors = 7;
    TEST_ASSERT_TRUE(nrf_diag_configure(11, 3, 1000));
    TEST_ASSERT_TRUE(nrf_diag_next(1000, &msg));
    TEST_ASSERT_EQUAL(NRF_MSG_DIAG_HEALTH, msg.id);
    TEST_ASSERT_EQUAL_UINT8(1, msg.u.diag_health.online);
    TEST_ASSERT_EQUAL_UINT16(1000, msg.u.diag_health.imu_age_ms);
    TEST_ASSERT_EQUAL_UINT16(UINT16_MAX, msg.u.diag_health.tof_age_ms);
    TEST_ASSERT_EQUAL_UINT32(6, msg.u.diag_health.imu_errors);
    TEST_ASSERT_EQUAL_UINT32(7, msg.u.diag_health.tof_errors);
    TEST_ASSERT_TRUE(nrf_diag_next(1002, &msg));
    TEST_ASSERT_EQUAL(NRF_MSG_DIAG_WDG, msg.id);
    TEST_ASSERT_FALSE(nrf_diag_next(1090, &msg));
    TEST_ASSERT_TRUE(nrf_diag_configure(0, 0, 1100));
    TEST_ASSERT_FALSE(nrf_diag_active(1101));
}

/** @brief 比赛自动从新帧开始，超过调试租期仍只发双编码器和完整点阵；上行不能替换它。 */
static void test_match_fixed_streams_without_uplink(void)
{
    nrf_msg_t msg;
    laser.seq = 10;
    TEST_ASSERT_TRUE(nrf_diag_configure(2, 4, 0));
    TEST_ASSERT_TRUE(nrf_diag_next(0, &msg)); // 退出调试时仍有七行没发
    mode = MODE_MATCH;
    unsigned enc = 0, grids = 0, row = 0;
    uint32_t seq = 0;
    for (uint32_t t = 0; t < 4000; t++)
    {
        tick_us = t * 1000u;
        if (t % TOF_PERIOD_MS == 0)
        {
            laser.seq++;
            laser.t_us = tick_us;
        }
        TEST_ASSERT_FALSE(nrf_diag_active(t));
        if (t == 1000)
            TEST_ASSERT_FALSE(nrf_diag_configure(15, 3, t));
        if (!nrf_match_next(t, &msg))
            continue;
        if (msg.id == NRF_MSG_DIAG_ENC)
        {
            TEST_ASSERT_EQUAL_INT32(-13, msg.u.diag_enc.count_a);
            TEST_ASSERT_EQUAL_INT32(27, msg.u.diag_enc.count_b);
            enc++;
        }
        else
        {
            TEST_ASSERT_EQUAL(NRF_MSG_DIAG_TOF_ROW, msg.id);
            if (!row)
                seq = msg.u.diag_tof_row.frame_seq;
            TEST_ASSERT_NOT_EQUAL_UINT32(10, seq);
            TEST_ASSERT_EQUAL_UINT32(seq, msg.u.diag_tof_row.frame_seq);
            TEST_ASSERT_EQUAL_UINT8(row, msg.u.diag_tof_row.row);
            row = (row + 1) % 8;
            grids += !row;
        }
    }
    TEST_ASSERT_EQUAL(40, enc);
    TEST_ASSERT_EQUAL(20, grids);
}

/** @brief 运行所有诊断行为测试并返回失败数。 */
int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_lease_wrap_and_bad_request);
    RUN_TEST(test_single_frozen_grid);
    RUN_TEST(test_high_profile_budget_and_fairness);
    RUN_TEST(test_congestion_and_mode_change);
    RUN_TEST(test_stale_and_offline);
    RUN_TEST(test_match_fixed_streams_without_uplink);
    return UNITY_END();
}
