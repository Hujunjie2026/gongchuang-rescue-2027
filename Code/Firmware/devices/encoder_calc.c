/**
 * @file encoder_calc.c
 * @brief 编码器计数纯计算的实现，接口见 encoder_calc.h，行为规格见 tests/test_encoder_calc.c。
 */
#include "encoder_calc.h"

int32_t encoder_calc_delta(uint16_t now, uint16_t prev)
{
    // 先按 16 位无符号相减：结果自动对 65536 取模，跨 0 ↔ 65535 回绕也对
    uint32_t diff = (uint16_t)(now - prev);
    // 再把 0..65535 解释成 −32768..32767：超过一半量程的视为反向。
    // 不直接强转 int16_t，因为超范围的无符号数转有符号是实现定义行为
    return (diff >= 32768u) ? (int32_t)diff - 65536 : (int32_t)diff;
}

int32_t encoder_calc_rpm_x10(int32_t delta_counts, uint32_t window_us)
{
    // 没有时间窗就谈不上转速，也避免除零
    if (window_us == 0u)
    {
        return 0;
    }
    // 换算系数 = 60e6 µs/分 × 10（0.1 rpm 单位）÷ 64000 计数/圈 = 9375，整除无舍入
    const int64_t rpm_x10_per_count_per_us = 600000000LL / ENCODER_COUNTS_PER_REV;
    // 先乘后除保住精度；64 位下 |delta| × 9375 最大约 2e13，不会溢出。C 的整数除法向零取整
    return (int32_t)((int64_t)delta_counts * rpm_x10_per_count_per_us / (int64_t)window_us);
}
