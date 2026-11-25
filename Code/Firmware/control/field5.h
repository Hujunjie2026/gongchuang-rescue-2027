/** @file field5.h @brief 5 m 方场开发路线，依据 T7 run-6b05d737；长度单位 mm，右转为正。 */
#ifndef FIELD5_H
#define FIELD5_H
#include "route_feedback.h"

enum { FIELD5_STEPS = 9, FIELD5_VERSION = 1 };
#define FIELD5_TRAVEL_PER_REV_MM ROUTE_TRAVEL_PER_REV_MM
typedef struct {
    int16_t travel_mm, turn_cdeg;
    uint16_t slot_ms;
} field5_leg_t;
extern const field5_leg_t field5_plan[FIELD5_STEPS];

/** @brief 在三个静止快照确认后初始化起点与编码器，仅由路线任务调用。 */
void field5_begin(const route_feedback_t *f);
/** @brief 进入当前段；index 取 0..8；基准为整条路线的计划航向。 */
void field5_enter(unsigned index, const route_feedback_t *f);
/** @brief 计算当拍左右驱动千分比和日志目标航向；phase 为段内毫秒，返回 false 即撤驱动。 */
bool field5_update(unsigned index, uint32_t phase, const route_feedback_t *f,
                   int16_t *target, int16_t *left, int16_t *right);
/** @brief 到达目标且静止后才允许在时限处换段；调用前需用当前快照更新。 */
bool field5_reached(void);
#endif
