/**
 * @file run_stats.h
 * @brief 在线均值 / 标准差（Welford 算法）：一个一个喂样本，不用存下全部数据。模块前缀 run_stats_。
 *
 * 用途：传感器噪声自测（Docs/tests/measurement-guide.md T13：SEN0628 每个测点、BMI323 每个轴的标准差），
 * 以后也可用于零偏标定。
 *
 * 原理速读：
 *   直接按定义 σ² = Σ(x − 均值)² / (n − 1) 要先知道均值，就得存全部样本；
 *   用 Σx² − n·均值² 一遍算完又会在 float 下严重抵消（例如 1000 mm ± 2 mm，两项都约 1e6，差只有几）。
 *   Welford 每来一个样本 x 更新：
 *       n    ← n + 1
 *       δ    ← x − mean            （新样本相对旧均值的偏差）
 *       mean ← mean + δ / n        （均值往新样本挪 1/n）
 *       M2   ← M2 + δ · (x − mean) （偏差平方和；第二个因子用新均值，抵消了舍入误差）
 *   样本方差 = M2 / (n − 1)，标准差 = √方差。只做小数相减，float 下也稳定。
 *   参考：B. P. Welford, Technometrics 4(3), 1962；Knuth TAOCP Vol.2 §4.2.2。
 * 不依赖 HAL，电脑端有单元测试（tests/test_run_stats.c）。
 */
#ifndef RUN_STATS_H
#define RUN_STATS_H

#include <stdint.h>

/** 累加器状态；用 run_stats_init 清零后使用 */
typedef struct
{
    uint32_t n;  /**< 样本数 */
    float mean;  /**< 当前均值（与样本同单位） */
    float m2;    /**< 偏差平方和（单位²） */
    float min;   /**< 最小样本 */
    float max;   /**< 最大样本 */
} run_stats_t;

/**
 * @brief 清零。
 * @param s 累加器
 */
void run_stats_init(run_stats_t *s);

/**
 * @brief 加入一个样本。
 * @param s 累加器
 * @param x 样本值（任意单位）
 *
 * 纯计算，约 10 条浮点指令；可在任何任务里调用，同一个累加器不能被多个任务同时写。
 */
void run_stats_add(run_stats_t *s, float x);

/**
 * @brief 样本标准差（除以 n − 1）。
 * @param s 累加器
 * @return 标准差，与样本同单位；样本数 < 2 时返回 0
 */
float run_stats_std(const run_stats_t *s);

#endif /* RUN_STATS_H */
