/** @file route_control.h
 * @brief 预装台架路线的移动目标航向反馈。原件索引见 Docs/tests/radio-dropout-review.md 的 47 s 路线。
 *
 * 原理速读：e 为目标减当前的最短航向差（°），r、w 为目标和实测角速度（°/s，右转为正）。
 * 完整左右轮差 d = b + 6.7·r + 4·e + (r−w)，单位 ‰。前进配平 b=−15、前馈、
 * 比例及 ±180‰ 差速上限来自历史脚本 L2040。假设左右轮增益差在倒车时仍来自同一侧，
 * 倒车取 b=+15，仅该项随基础轮速反号。倒车配平及速差阻尼 1‰/(°/s) 均待实车整定。
 * 左−右=d，保留一侧基础速度，仅减小另一侧速度幅值；倒车也沿相同符号纠偏。
 * Docs/tests/data/T7/run-6b05d737.csv 在 0..19.45 s 的直行和右弧均有持续正误差。
 * 有状态入口增加 2·∫e dt（‰），最多 ±50‰，积分仅使用实际轮差余量；以上积分参数待实车验证。
 * 原地转以每侧 u=8·e−2·w 驱动 (+u,−u)，接近目标即滑行。低速参数待核实，
 * ±150‰ 上限取自 Docs/tests/measurement-guide.md §T7 的 11/18 原地转记录。
 */
#ifndef ROUTE_CONTROL_H
#define ROUTE_CONTROL_H

#include <stdbool.h>
#include <stdint.h>

/** 每段独立的积分状态，用 {0} 初始化；换段、换向、取消或传感器失效后重新清零。 */
typedef struct
{
    int32_t error_cdeg_ms; /**< 有界角差积分，单位 0.01°·ms，由控制器维护。 */
} route_heading_state_t;

/** @brief 对移动目标逐拍积分并纠偏，旧 heading 接口的输入单位、输出约定均适用。
 * @param state 当前段的非空独占状态，任务逐拍调用一次。
 * @param base,target_cdeg,yaw_cdeg 基础速度（‰）及目标、实测 HWT 航向（0.01°，右正）。
 * @param target_rate_mdps,wz_mdps 目标和实测角速度（0.001°/s，有符号）。
 * @param dt_ms 实际经过毫秒数；0 保留积分，超过 100 ms 或 base 为零则清空积分。
 * @param left,right 非空且不同的左右履带输出（±800‰）。无返回值。
 */
void route_control_heading_step(route_heading_state_t *state, int16_t base, int16_t target_cdeg,
                                int16_t yaw_cdeg, int32_t target_rate_mdps, int32_t wz_mdps,
                                uint16_t dt_ms, int16_t *left, int16_t *right);

/** @brief 对向履带跟踪固定绝对航向，纯计算。返回 true 表示本拍角差 ≤2° 且角速 ≤4°/s。
 * @param target_cdeg,yaw_cdeg 目标与当前 HWT 航向（0.01°，右正），取最短角差。
 * @param wz_mdps 实测 HWT 角速度（0.001°/s，整个 int32_t 范围）。
 * @param max_permille 单侧占空比上限（‰），限制在 0..150；0 禁止输出。
 * @param left,right 非空且不同的左右履带输出（‰），等幅反向。角差进入窗口即滑行。
 * @note 上层负责样本新鲜度、连续稳定时间与整段超时。
 */
bool route_control_pivot(int16_t target_cdeg, int16_t yaw_cdeg, int32_t wz_mdps, uint16_t max_permille,
                         int16_t *left, int16_t *right);

/** @brief 跟踪移动目标航向；纯计算，可重入，调用方负责目标时间线、有效性及 28° 中止。
 * @param base 基础占空比 ‰，正前负后，钳位 ±800，零时停车。
 * @param target_cdeg,yaw_cdeg 目标和实测 HWT 原始航向，单位 0.01°，典型 ±18000。
 * @param target_rate_mdps,wz_mdps 目标和实测角速度，单位 0.001°/s，支持 int32_t 全范围。
 * @param left,right 不同的非空输出指针；物理左右履带占空比 ‰，均限制在 ±800。
 */
void route_control_heading(int16_t base, int16_t target_cdeg, int16_t yaw_cdeg, int32_t target_rate_mdps,
                           int32_t wz_mdps, int16_t *left, int16_t *right);

/** @brief 目标角速度为零时保持固定航向；纯计算，可重入，无时间或硬件依赖。
 * @param base 有符号基础占空比（‰），正为前进，工作范围 −800..800，越界钳位。
 *             为零时两轮滑行；纠偏最多将慢侧降到零。
 * @param target_cdeg 目标 HWT 原始航向，单位 0.01°；通常 −18000..18000。
 * @param yaw_cdeg 当前 HWT 原始航向，同目标单位和符号，自动取最短角差。
 * @param wz_mdps 同一符号的 Z 角速度，单位 0.001°/s；接受整个 int32_t 范围。
 * @param left, right 两个不同的非空输出地址，物理左、右轮，范围 −800..800‰。
 * @note 上层负责检查样本新鲜度，失效时撤销路线。无返回值。
 */
void route_control_straight(int16_t base, int16_t target_cdeg, int16_t yaw_cdeg, int32_t wz_mdps,
                            int16_t *left, int16_t *right);

#endif
