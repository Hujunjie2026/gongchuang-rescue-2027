/** @file archive_clock.h @brief 档案的上电单调时间与 PC UTC 映射，计数器依据 bsp/time_us.h。 */
#ifndef ARCHIVE_CLOCK_H
#define ARCHIVE_CLOCK_H

#include <stdbool.h>
#include <stdint.h>
#include "cli.h"

/** 档案开轮和封轮各取一份。同一上电周期内可用任一有效端点换算样本。
 * 持久字段分别为 mono_us、utc_us（各 u64、小端）和 utc_valid（u8，0/1）；
 * 不直接保存 C 结构体的填充字节。无 UTC 时仍保留单调时间，utc_us 写 0。
 */
typedef struct {
    uint64_t mono_us; /**< 上电后 TIM2 微秒数，已扩展 32 位回绕。 */
    uint64_t utc_us;  /**< Unix UTC 微秒，自 1970-01-01 起，不计闰秒。 */
    bool utc_valid;
} archive_clock_snapshot_t;

/** @brief 仅任务启动时、首次选择 RTC 时钟前调用。空备份域最多等待 LSE 起振 1.5 s；
 * 已选源立即返回，调用方保留原有的未起振回退路径。 */
void archive_clock_prepare(void);

/** @brief COM3 的 archive CLOCK、time、clock 共用处理器。argc 含命令名，参数为 ASCII。 */
cli_result_t archive_clock_cmd(int argc, char *argv[]);

/** @brief 在 COM3 任务接收 PC Unix UTC 微秒，设为此刻的映射；仅任务调用。 */
void archive_clock_set_utc_us(uint64_t utc_us);

/** @brief 获取同一时刻的单调时间及 UTC，供任务在开轮、封轮或查询时调用。 */
archive_clock_snapshot_t archive_clock_snapshot(void);

/** @brief 以同一上电周期的有效端点 anchor 换算 mono_us，可早于或晚于端点。
 * 纯计算、可重入。UTC 未知或超出 u64 范围返回 false，并保持输出原值。 */
bool archive_clock_to_utc(const archive_clock_snapshot_t *anchor, uint64_t mono_us, uint64_t *utc_us);

#endif
