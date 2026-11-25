/** @file field5.c @brief 5 m 虚拟场地的开发路线，见 Docs/tests/measurement-guide.md 的 T7 记录。
 * 原理：A 右轮向前为正、B 左轮向前为负。ds = (dA − dB) πD / (2N)，
 * D = 含履带有效直径 60 mm，N = 每输出轴转 64000 counts。HWT 右转为正，
 * 起点向内为 +y，故 dx=ds·sin(yaw−yaw0)，dy=ds·cos(yaw−yaw0)。
 * 里程估计用于控制行程和检测偏离；履带打滑和未知障碍物不能由此定位。
 */
#include "field5.h"
#include "route_control.h"
#include <math.h>
#include <stdlib.h>

// 首段留出进场距离；4 个转角均先停稳再原地转。9 个时限共 47 s。
const field5_leg_t field5_plan[FIELD5_STEPS] = {
    {1200,0,7000}, {0,9000,6000}, {800,0,4000}, {0,-9000,6000},
    {800,0,4000}, {0,-9000,6000}, {800,0,4000}, {0,-9000,6000}, {800,0,4000}
};

enum { START_X_MM = 2500, FIELD_MM = 5000, CENTER_MARGIN_MM = 400,
       CORRIDOR_MM = 180, OVERRUN_MM = 100, COAST_MM = 18, HOLD_MS = 200,
       STRAIGHT_ABORT_CDEG = 1200, PIVOT_MAX_PERMILLE = 150, STALL_WINDOW_MS = 750 };
static const float rad_per_cdeg = 0.0001745329252f;
static float x, y, leg_x, leg_y, axis_x, axis_y, right_mm, left_mm;
static float progress_mark;
static int16_t yaw0, planned_heading;
static route_feedback_t previous;
static uint32_t previous_ms, stable_ms, progress_ms, pivot_quiet_ms;
static float pivot_travel_mm;
static int pivot_floor;
static float rest_left_mm, rest_right_mm;
static bool coasting, reached;
static route_heading_state_t integral;

/** @brief 将任意累计厘度折入 [-18000,18000)，适用于跨越 ±180° 的角差。 */
static int16_t wrap(int32_t angle)
{
    angle %= 36000;
    if (angle >= 18000) angle -= 36000;
    if (angle < -18000) angle += 36000;
    return (int16_t)angle;
}

void field5_begin(const route_feedback_t *f)
{
    x = leg_x = START_X_MM;
    // 车尾中点对准起始边中点。y 表示从起始轮轴算起的向内位移，不猜轮轴到车尾的长度。
    y = leg_y = 0;
    yaw0 = f->yaw_cdeg;
    previous = *f;
    planned_heading = 0;
    axis_x = 0;
    axis_y = 1;
}

void field5_enter(unsigned index, const route_feedback_t *f)
{
    (void)f;
    // 用名义几何推进参考点；实际偏差不能在每次换段时被当作新的坐标零点。
    if (index > 0)
    {
        leg_x += field5_plan[index-1].travel_mm * axis_x;
        leg_y += field5_plan[index-1].travel_mm * axis_y;
    }
    planned_heading = wrap(planned_heading + field5_plan[index].turn_cdeg);
    axis_x = sinf(planned_heading * rad_per_cdeg);
    axis_y = cosf(planned_heading * rad_per_cdeg);
    left_mm = right_mm = progress_mark = 0;
    previous_ms = stable_ms = progress_ms = 0;
    rest_left_mm = rest_right_mm = 0;
    coasting = reached = false;
    pivot_quiet_ms = 0;
    pivot_travel_mm = 0;
    pivot_floor = 0;
    integral = (route_heading_state_t){0};
}

/** @brief 直行按剩余距离减速，末段低速滑行；起步按实际经过毫秒逐渐给占空比。 */
static int16_t straight_duty(float remaining, uint32_t phase)
{
    // 11/18 的 150‰ 能在地面起步；约最后 0.5 m 逐渐减速，整段上限 800‰。
    int32_t from_distance = 150 + (int32_t)(remaining * 1.3f);
    int32_t from_start = 150 + (int32_t)phase;
    int32_t duty = from_distance < from_start ? from_distance : from_start;
    return duty < 800 ? (int16_t)duty : 800;
}

bool field5_update(unsigned index, uint32_t phase, const route_feedback_t *f,
                   int16_t *target, int16_t *left, int16_t *right)
{
    *left = *right = 0;
    *target = wrap(yaw0 + planned_heading);
    if (!f->hwt_valid || index >= FIELD5_STEPS || phase < previous_ms) return false;
    const field5_leg_t *leg = &field5_plan[index];
    uint32_t dt = phase - previous_ms;
    previous_ms = phase;
    // 只有轮程和航向同时可信才能推进位姿；BMI 仅参与角速阻尼。
    float dl, dr;
    if (!route_feedback_delta(&previous, f, dt, &dl, &dr))
        return false;
    int32_t rate = route_feedback_rate(f);
    float ds = (dl + dr) * 0.5f;
    float mid = (wrap(previous.yaw_cdeg - yaw0) + 0.5f * wrap(f->yaw_cdeg - previous.yaw_cdeg)) * rad_per_cdeg;
    x += ds * sinf(mid);
    y += ds * cosf(mid);
    previous = *f;
    left_mm += dl;
    right_mm += dr;
    // 第一段从边中点向内，允许 5 mm 计数/定位误差；此后仅在内侧换向。
    float min_y = index == 0 ? -5.0f : CENTER_MARGIN_MM;
    if (x < CENTER_MARGIN_MM || x > FIELD_MM-CENTER_MARGIN_MM ||
        y < min_y || y > FIELD_MM-CENTER_MARGIN_MM) return false;

    int16_t error = wrap((int32_t)*target - f->yaw_cdeg);
    bool at_goal;
    float progress;
    if (leg->turn_cdeg)
    {
        // 原地转只允许角度进展，底盘中心明显离开转向点或反方向转过头即中止。
        float dx = x - leg_x, dy = y - leg_y;
        int32_t signed_error = leg->turn_cdeg > 0 ? error : -error;
        if (dx*dx + dy*dy > CORRIDOR_MM*CORRIDOR_MM || signed_error > 10400 || signed_error < -1200)
            return false;
        at_goal = route_control_pivot(*target, f->yaw_cdeg, rate, PIVOT_MAX_PERMILLE, left, right);
        // T7 实录：窗外剩 8.76°，70‰ 持续失转。仅在两轮累计近静止且两种角速都低时加力。
        pivot_travel_mm += fabsf(dl) + fabsf(dr);
        if (*left == 0 || abs(rate) > 4000 || abs(f->wz_mdps) > 4000 || pivot_travel_mm >= 0.20f)
        {
            pivot_quiet_ms = 0;
            pivot_travel_mm = 0;
        }
        else
        {
            // 至少持续一个 100 ms 静止窗口才辨识死区，斜坡 0.5‰/ms，保持原进展看门狗。
            pivot_quiet_ms += dt;
            int floor = abs(*left) + (int)(pivot_quiet_ms / 2);
            if (floor > PIVOT_MAX_PERMILLE) floor = PIVOT_MAX_PERMILLE;
            if (pivot_quiet_ms >= 100 && abs(*left) < PIVOT_MAX_PERMILLE && floor > pivot_floor)
                pivot_floor = floor;
        }
        // 窗外起转后保留本段已获得的低速补偿，避免刚有轮程又掉回死区。
        // 随角速用原控制器的 2‰/(°/s) 减力；制动、到位和反向修正采用原控制器。
        int direction = leg->turn_cdeg > 0 ? 1 : -1;
        int moving_floor = pivot_floor - abs(rate) / 500;
        if (*left * direction > 0 && error * direction > 0 && abs(*left) < moving_floor)
        {
            *left = error > 0 ? moving_floor : -moving_floor;
            *right = -*left;
        }
        if (!*left) pivot_floor = 0;
        // 两轮须在本段实际向相反方向转动；偏航慢慢漂到目标也不能被视为转弯成功。
        if (at_goal && (direction*left_mm < 10 || -direction*right_mm < 10))
            return false;
        progress = (9000 - abs(error)) * 0.1f; // 1° 对应 10 个进展单位。
    }
    else
    {
        // 沿计划直线投影实际位置，监控侧偏、越过终点以及单边履带停转。
        float along = (x-leg_x)*axis_x + (y-leg_y)*axis_y;
        float across = (x-leg_x)*axis_y - (y-leg_y)*axis_x;
        float remaining = leg->travel_mm - along;
        if (fabsf(across) > CORRIDOR_MM || remaining < -OVERRUN_MM || abs(error) > STRAIGHT_ABORT_CDEG ||
            left_mm < -20 || right_mm < -20 || fabsf(left_mm-right_mm) > CORRIDOR_MM)
            return false;
        if (remaining <= COAST_MM) coasting = true;
        at_goal = coasting && remaining <= COAST_MM && abs(error) <= 600;
        if (!coasting)
            route_control_heading_step(&integral, straight_duty(remaining, phase), *target, f->yaw_cdeg,
                                       0, rate, (uint16_t)dt, left, right);
        progress = fminf(left_mm, right_mm);
    }
    // 一直有驱动需求却没有行程或转角进展时提前退出，避免持续顶着障碍物。
    if (at_goal || phase - progress_ms >= STALL_WINDOW_MS)
    {
        if (!at_goal && progress < progress_mark + 5.0f)
        {
            *left = *right = 0;
            return false;
        }
        progress_ms = phase;
        progress_mark = progress;
    }
    // 累加整段停稳窗口内每一侧的绝对行程，缓慢爬行和往返运动都不能逐拍抵消。
    rest_left_mm += fabsf(dl);
    rest_right_mm += fabsf(dr);
    if (at_goal && rest_left_mm < 0.20f && rest_right_mm < 0.20f &&
        abs(f->wz_mdps) <= 4000 && abs(rate) <= 4000)
        stable_ms += dt;
    else
    {
        stable_ms = 0;
        rest_left_mm = rest_right_mm = 0;
    }
    reached = stable_ms >= HOLD_MS;
    return true;
}

bool field5_reached(void)
{
    return reached;
}
