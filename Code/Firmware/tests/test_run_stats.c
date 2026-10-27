/**
 * @file test_run_stats.c
 * @brief run_stats（Welford 在线均值 / 标准差）的电脑端单元测试。
 *
 * 期望值手算：{2,4,4,4,5,5,7,9} 均值 5，偏差平方和 32，样本方差 32/7，标准差 2.138。
 */
#include "unity.h"
#include "run_stats.h"

/** @brief Unity 在每个测试前调用：每个测试自己初始化累加器。 */
void setUp(void)
{
}

/** @brief Unity 在每个测试后调用：无资源。 */
void tearDown(void)
{
}

/** @brief 少于 2 个样本时标准差为 0，不除以 0。 */
static void test_fewer_than_two_samples(void)
{
    run_stats_t s;
    run_stats_init(&s);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, run_stats_std(&s));
    run_stats_add(&s, 3.0f);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, run_stats_std(&s));
    TEST_ASSERT_EQUAL_FLOAT(3.0f, s.mean);
    TEST_ASSERT_EQUAL_FLOAT(3.0f, s.min);
    TEST_ASSERT_EQUAL_FLOAT(3.0f, s.max);
}

/** @brief 经典 8 个样本：均值 5、样本标准差 √(32/7) ≈ 2.13809，最小 2、最大 9。 */
static void test_known_set(void)
{
    const float x[8] = {2, 4, 4, 4, 5, 5, 7, 9};
    run_stats_t s;
    run_stats_init(&s);
    for (int i = 0; i < 8; i++)
    {
        run_stats_add(&s, x[i]);
    }
    TEST_ASSERT_EQUAL_UINT32(8, s.n);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 5.0f, s.mean);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 2.13809f, run_stats_std(&s));
    TEST_ASSERT_EQUAL_FLOAT(2.0f, s.min);
    TEST_ASSERT_EQUAL_FLOAT(9.0f, s.max);
}

/**
 * @brief 大均值小噪声（模拟 1000 mm ± 1 mm）不抵消：交替 999 / 1001 共 10000 个，
 *        标准差应约为 1.00005（n/(n−1) 修正），朴素 Σx² 公式在 float 下这里会算出明显错误。
 */
static void test_large_offset_is_stable(void)
{
    run_stats_t s;
    run_stats_init(&s);
    for (int i = 0; i < 10000; i++)
    {
        run_stats_add(&s, (i & 1) ? 1001.0f : 999.0f);
    }
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 1000.0f, s.mean);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 1.00005f, run_stats_std(&s));
}

/** @brief 全部相同的样本标准差为 0（M2 舍入出负数也钳到 0）。 */
static void test_constant_samples(void)
{
    run_stats_t s;
    run_stats_init(&s);
    for (int i = 0; i < 100; i++)
    {
        run_stats_add(&s, 0.1f);
    }
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, run_stats_std(&s));
}

/** @brief 测试入口。 @return Unity 失败计数 */
int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_fewer_than_two_samples);
    RUN_TEST(test_known_set);
    RUN_TEST(test_large_offset_is_stable);
    RUN_TEST(test_constant_samples);
    return UNITY_END();
}
