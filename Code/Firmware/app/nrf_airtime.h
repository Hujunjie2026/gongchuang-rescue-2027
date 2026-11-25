/** @file nrf_airtime.h @brief 单无线收发器的后台发送时隙，见 nrf-link.md §3.2。 */
#ifndef NRF_AIRTIME_H
#define NRF_AIRTIME_H
#include <stdbool.h>
#include <stdint.h>

enum { NRF_READ_GUARD_MS = 12, NRF_READ_DEFER_MAX_MS = 50, NRF_COMMAND_DEFER_MAX_MS = 200 };

/** @brief 状态包原定时刻、普通静默截止、READ 接收截止均为可回绕的毫秒 tick。
 * @return 受两种顺延上限约束的实际到期时刻。无状态，可重入；时差须小于半个计数周期。
 */
static inline uint32_t nrf_state_due(uint32_t scheduled, uint32_t quiet_until, uint32_t read_until)
{
    // 在有符号相对时间上分别限幅；只要有一个窗口仍需接收，就避开它。
    int32_t command_delay = (int32_t)(quiet_until - scheduled);
    int32_t read_delay = (int32_t)(read_until - scheduled);
    if (command_delay > NRF_COMMAND_DEFER_MAX_MS) command_delay = NRF_COMMAND_DEFER_MAX_MS;
    if (read_delay > NRF_READ_DEFER_MAX_MS) read_delay = NRF_READ_DEFER_MAX_MS;
    int32_t delay = command_delay > read_delay ? command_delay : read_delay;
    return delay > 0 ? scheduled + (uint32_t)delay : scheduled;
}
/** @brief 计算下一状态间隔（ms）；previous_ms 取 normal_ms 或其 2、4 倍。
 * 布尔参数分别为调试态、状态发送成功、READ 回执成功。无状态，可重入。
 */
static inline uint32_t nrf_status_period(uint32_t previous_ms, uint32_t normal_ms,
                                         bool debug, bool state_ok, bool read_delivered)
{
    // 只在调试态且两类下行都没有成功时退避；任一恢复即回正常周期。
    if (!debug || state_ok || read_delivered)
        return normal_ms;
    return previous_ms < 4u * normal_ms ? 2u * previous_ms : previous_ms;
}
#endif
