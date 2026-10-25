/**
 * @file time_sync.c
 * @brief 时钟偏移估计的实现，原理见 time_sync.h，行为规格见 tests/test_time_sync.c。
 */
#include "time_sync.h"

void time_sync_init(time_sync_t *ts)
{
    *ts = (time_sync_t){0};
}

bool time_sync_add(time_sync_t *ts, uint32_t t_req, uint32_t cam_us, uint32_t t_resp)
{
    // RTT：32 位无符号相减，跨回绕也对
    uint32_t rtt = t_resp - t_req;
    ts->last_rtt_us = rtt;
    // RTT 过大：误差上限 RTT/2 太大，丢弃（见 TIME_SYNC_MAX_RTT_US 的说明）
    if (rtt > TIME_SYNC_MAX_RTT_US)
    {
        ts->rejected++;
        return false;
    }
    // 相机收到请求的时刻在 STM32 时钟上的估计（路程对称假设）
    uint32_t t_mid = t_req + rtt / 2u;
    // offset = cam_us − t_mid，按 32 位补码解释为有符号数（GCC 规定按位模式转换）
    int32_t off = (int32_t)(cam_us - t_mid);

    // 存进环形窗口，满了就覆盖最旧的
    ts->offsets[ts->next] = off;
    ts->next = (ts->next + 1u) % TIME_SYNC_WINDOW;
    if (ts->count < TIME_SYNC_WINDOW)
    {
        ts->count++;
    }
    ts->accepted++;
    return true;
}

bool time_sync_offset(const time_sync_t *ts, int32_t *offset_us)
{
    if (ts->count == 0u)
    {
        return false;
    }
    // 以最新样本为参考，取各样本相对它的差值再求中位数：两个时钟毫无关系时偏移可能在 ±2^31 附近，
    // 直接比较大小会被回绕打乱；相对差值都很小（同一对时钟的偏移只缓慢漂移），排序才可靠
    int32_t ref = ts->offsets[(ts->next + TIME_SYNC_WINDOW - 1u) % TIME_SYNC_WINDOW];
    int32_t d[TIME_SYNC_WINDOW];
    for (uint32_t i = 0; i < ts->count; i++)
    {
        d[i] = (int32_t)((uint32_t)ts->offsets[i] - (uint32_t)ref);
    }
    // 插入排序：最多 9 个元素，简单可靠
    for (uint32_t i = 1; i < ts->count; i++)
    {
        int32_t v = d[i];
        uint32_t j = i;
        while (j > 0u && d[j - 1u] > v)
        {
            d[j] = d[j - 1u];
            j--;
        }
        d[j] = v;
    }
    // 奇数个取正中间；偶数个（窗口未满时）取中间两个里较小的那个，不做平均以免引入舍入
    int32_t med = d[(ts->count - 1u) / 2u];
    *offset_us = (int32_t)((uint32_t)ref + (uint32_t)med);
    return true;
}

uint32_t time_sync_cam_to_mcu(int32_t offset_us, uint32_t cam_us)
{
    // t_mcu = cam_us − offset，32 位回绕
    return cam_us - (uint32_t)offset_us;
}
