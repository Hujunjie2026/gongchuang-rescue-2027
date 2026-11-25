/** @file route_feedback.h @brief T7 路线观测与质量检查，坐标和单位见 measurement-guide.md §T7。 */
#ifndef ROUTE_FEEDBACK_H
#define ROUTE_FEEDBACK_H
#include <stdbool.h>
#include <stdint.h>

typedef struct
{
    uint32_t hwt_ms, imu_us;
    int32_t enc[2], wz_mdps, acc_mg[3], gyro_mdps[3];
    int16_t yaw_cdeg;
    bool hwt_valid, imu_valid, selftest_passed;
    bool rate_pair_fresh; /**< 采集时两路各自年龄均 ≤20 ms（两个控制周期），只影响阻尼配对。 */
} route_feedback_t;

#define ROUTE_TRAVEL_PER_REV_MM 188.49556f /* T7 已确认有效直径 60 mm，周长 πD。 */
enum { ROUTE_FRESH_MS = 150, ROUTE_PAIR_MS = 20 };

/** @brief 相邻两拍快照和实际间隔 dt_ms（ms），输出左、右轮有符号行程（mm）。
 * 返回 false 表示间隔、航向、角速或轮程超限，应撤驱动；纯计算，可重入。
 */
bool route_feedback_delta(const route_feedback_t *before, const route_feedback_t *after,
                          uint32_t dt_ms, float *dl, float *dr);

/** @brief 对已通过主观测检查的快照求阻尼角速（mdps，右正），纯计算，可重入。 */
int32_t route_feedback_rate(const route_feedback_t *f);
#endif
