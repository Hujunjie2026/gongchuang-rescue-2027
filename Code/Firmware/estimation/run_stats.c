/**
 * @file run_stats.c
 * @brief Welford 在线均值 / 标准差的实现，原理见 run_stats.h。
 */
#include "run_stats.h"

#include <math.h>

void run_stats_init(run_stats_t *s)
{
    s->n = 0;
    s->mean = 0.0f;
    s->m2 = 0.0f;
    s->min = 0.0f;
    s->max = 0.0f;
}

void run_stats_add(run_stats_t *s, float x)
{
    // 第一个样本同时初始化最小 / 最大值
    if (s->n == 0u)
    {
        s->min = x;
        s->max = x;
    }
    else if (x < s->min)
    {
        s->min = x;
    }
    else if (x > s->max)
    {
        s->max = x;
    }
    // Welford 更新：δ 用旧均值，M2 的第二个因子用新均值
    s->n++;
    float delta = x - s->mean;
    s->mean += delta / (float)s->n;
    s->m2 += delta * (x - s->mean);
}

float run_stats_std(const run_stats_t *s)
{
    // 少于 2 个样本时方差无定义，返回 0
    if (s->n < 2u)
    {
        return 0.0f;
    }
    // 舍入可能让 M2 出现极小的负数，开方前钳到 0
    float var = s->m2 / (float)(s->n - 1u);
    return var > 0.0f ? sqrtf(var) : 0.0f;
}
