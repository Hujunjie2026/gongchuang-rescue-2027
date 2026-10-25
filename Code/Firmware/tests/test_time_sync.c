/**
 * @file test_time_sync.c
 * @brief 时钟偏移估计的电脑端单元测试（第 4 项 seam D，2026-10-26 与用户确认）。
 *
 * 期望值按协议 v0.2 §4 的公式手算：RTT = t_resp − t_req，offset = cam_us − (t_req + RTT/2)。
 */
#include "unity.h"
#include "time_sync.h"

static time_sync_t ts;

/** @brief Unity 在每个测试前调用：清空估计器。 */
void setUp(void)
{
    time_sync_init(&ts);
}

/** @brief Unity 在每个测试后调用。 */
void tearDown(void)
{
}

/**
 * @brief 一个样本：t_req = 1000、t_resp = 1200 → RTT 200，相机收到时刻在 STM32 时钟上是 1100；
 *        cam_us = 50100 → offset = 49000。
 */
static void test_single_sample_offset(void)
{
    int32_t off = 0;
    TEST_ASSERT_FALSE(time_sync_offset(&ts, &off)); // 还没有样本

    TEST_ASSERT_TRUE(time_sync_add(&ts, 1000u, 50100u, 1200u));

    TEST_ASSERT_TRUE(time_sync_offset(&ts, &off));
    TEST_ASSERT_EQUAL_INT32(49000, off);
    TEST_ASSERT_EQUAL_UINT32(200, ts.last_rtt_us);
}

/**
 * @brief 跨 u32 回绕：t_req = 0xFFFFFF00（= −256）、t_resp = 100 → RTT = 356，相机收到时刻 = −256 + 178 = −78；
 *        cam_us = 500 → offset = 500 − (−78) = 578。
 */
static void test_offset_across_wraparound(void)
{
    int32_t off = 0;
    TEST_ASSERT_TRUE(time_sync_add(&ts, 0xFFFFFF00u, 500u, 100u));
    TEST_ASSERT_TRUE(time_sync_offset(&ts, &off));
    TEST_ASSERT_EQUAL_INT32(578, off);
    TEST_ASSERT_EQUAL_UINT32(356, ts.last_rtt_us);
}

/**
 * @brief 中位数：5 个样本的偏移依次是 100、105、98、102、5000（最后一个离群；RTT 都是 0，偏移 = cam_us − t_req）
 *        → 排序后 98、100、102、105、5000，中位数 102；离群值放在最后，「只取最新样本」的实现会得到 5000。
 */
static void test_median_rejects_outlier(void)
{
    const int32_t offs[] = {100, 105, 98, 102, 5000};
    for (unsigned i = 0; i < 5; i++)
    {
        uint32_t t = 1000u * i;
        TEST_ASSERT_TRUE(time_sync_add(&ts, t, t + (uint32_t)offs[i], t));
    }
    int32_t off = 0;
    TEST_ASSERT_TRUE(time_sync_offset(&ts, &off));
    TEST_ASSERT_EQUAL_INT32(102, off);
}

/**
 * @brief 偏移跨 ±2^31 边界（两个时钟毫无关系时可能出现）：三个样本 0x7FFFFFF0、0x80000005、0x7FFFFFFA，
 *        在 32 位圆周上依次是 …F0 < …FA < 80000005，中位数应为 0x7FFFFFFA = 2147483642。
 *        直接按有符号数排序会把 0x80000005（−2147483643）排到最前，得到错误的 0x7FFFFFF0。
 */
static void test_median_across_int32_boundary(void)
{
    const uint32_t offs[] = {0x7FFFFFF0u, 0x80000005u, 0x7FFFFFFAu};
    for (unsigned i = 0; i < 3; i++)
    {
        TEST_ASSERT_TRUE(time_sync_add(&ts, 0u, offs[i], 0u)); // RTT 0：offset = cam_us
    }
    int32_t off = 0;
    TEST_ASSERT_TRUE(time_sync_offset(&ts, &off));
    TEST_ASSERT_EQUAL_INT32(2147483642, off);
}

/** @brief RTT = 20001 µs（超过 20 ms 上限）的样本丢弃，不改变估计、rejected 计 1；RTT = 20000 正好可以。 */
static void test_large_rtt_rejected(void)
{
    TEST_ASSERT_FALSE(time_sync_add(&ts, 0u, 999u, 20001u));
    int32_t off = 0;
    TEST_ASSERT_FALSE(time_sync_offset(&ts, &off));
    TEST_ASSERT_EQUAL_UINT32(1, ts.rejected);
    TEST_ASSERT_EQUAL_UINT32(20001, ts.last_rtt_us);

    TEST_ASSERT_TRUE(time_sync_add(&ts, 0u, 20000u, 20000u));
    TEST_ASSERT_TRUE(time_sync_offset(&ts, &off));
    TEST_ASSERT_EQUAL_INT32(10000, off); // 20000 − (0 + 10000)
}

/** @brief 换算：offset = 49000 时，相机 60000 µs 对应 STM32 11000 µs；负偏移与回绕同样成立。 */
static void test_cam_to_mcu(void)
{
    TEST_ASSERT_EQUAL_UINT32(11000u, time_sync_cam_to_mcu(49000, 60000u));
    TEST_ASSERT_EQUAL_UINT32(1500u, time_sync_cam_to_mcu(-1000, 500u));
    TEST_ASSERT_EQUAL_UINT32(0xFFFFFF9Cu, time_sync_cam_to_mcu(200, 100u)); // 100 − 200 = −100
}

/**
 * @brief 测试入口：依次运行本文件的全部测试。
 * @return 失败的测试个数，0 表示全部通过（ctest 据此判定）
 */
int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_single_sample_offset);
    RUN_TEST(test_offset_across_wraparound);
    RUN_TEST(test_median_rejects_outlier);
    RUN_TEST(test_median_across_int32_boundary);
    RUN_TEST(test_large_rtt_rejected);
    RUN_TEST(test_cam_to_mcu);
    return UNITY_END();
}
