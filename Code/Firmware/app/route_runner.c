/** @file route_runner.c @brief T7 全流程开发测试：先验收整份计划，再由车载时钟执行。
 * 单一任务拥有计划和 Flash；无线只负责投递，运行过程不读取连接状态。线序见 nrf-link.md §3.2。
 */
#include "route_runner.h"
#include "route_control.h"
#include "field5.h"
#include "run_store.h"
#include "sample_log.h"
#include "motor.h"
#include "params.h"
#include <string.h>

enum { EMPTY, STAGED, PREPARING, RUNNING, READY, FAULT };
enum { STATUS = 1, STEP, START, READ_LOG, COMMIT, STOP, FIELD_PLAN };
enum { OK, BUSY, INVALID, WRONG_RUN, IO_ERROR };
enum { PLAN_LIMIT = 64, TIME_LIMIT_MS = 120000, SAMPLE_MS = 50, LEASE_MS = 80,
       SAMPLE_BYTES = 64, STEP_BYTES = 8, MAX_DUTY = 800, CHUNK = 11,
       HEADING_ABORT_CDEG = 2800 }; // 11 月 18 日 47 秒路线的航向误差终止阈值。

/** 稳定的无线原因码；预检拒绝按第一项阻塞条件上报。见 nrf-link.md §3。 */
enum { WHY_NONE, WHY_COMPLETE, WHY_STOP, WHY_SELFTEST, WHY_HEADING, WHY_IMU, WHY_ROLLING,
       WHY_DRIVE, WHY_FEEDBACK, WHY_TARGET, WHY_DEADLINE, WHY_LOG, WHY_RECOVERED, WHY_INHIBITED };
static uint8_t reason;
static bool had_output;
static uint32_t status_id;

static uint8_t steps[PLAN_LIMIT][STEP_BYTES];
static uint8_t state, count, current;
static uint32_t id, duration_ms, started_ms, end_ms, next_sample_ms;
static bool prepared, entered, recovery_attempted;
static int16_t target, left, right;
static int16_t segment_heading;
static bool stop_requested;
static bool field_plan;
static route_heading_state_t heading_state;
static uint32_t feedback_time;
static route_feedback_t previous_feedback;
static uint8_t still_samples;
static uint32_t still_time;
static int32_t still_counts[2];

route_status_t route_runner_status(void)
{
    // phase 0 空闲、1 已暂存、2 预检、3 运行、4 结束、5 故障。
    route_status_t out = {.phase = state, .reason = reason, .run_id = status_id,
                          .flags = had_output ? 1u : 0u};
    {
        // 归档选择独立于运动阶段，运行时仍能报告此前待提取的旧 NOR。
        run_store_info_t saved = run_store_info();
        if (saved.state == RUN_STORE_READY)
        {
            out.archive_id = saved.id;
            out.archive_flags = saved.flags;
            if (saved.partial)
                out.flags |= 2u;
        }
    }
    if (state == FAULT)
        out.reason = WHY_LOG;
    if (state == EMPTY && reason == WHY_STOP)
        out.phase = READY; // 准备期间已停车，日志尚未开槽。
    return out;
}

/** @brief 将累计航向厘度折算到 HWT101 的有符号半圈范围，纯计算。 */
static int16_t wrap_heading(int32_t angle)
{
    angle %= 36000;
    if (angle < -18000)
        angle += 36000;
    if (angle >= 18000)
        angle -= 36000;
    return (int16_t)angle;
}

/** @brief 从协议字节取小端 16 位无符号数。所有编解码均支持非对齐缓冲。 */
static uint16_t get16(const uint8_t *p)
{
    return (uint16_t)(p[0] | ((uint16_t)p[1] << 8));
}

/** @brief 从协议字节取小端 32 位无符号数。 */
static uint32_t get32(const uint8_t *p)
{
    return get16(p) | ((uint32_t)get16(p + 2) << 16);
}

/** @brief 以小端顺序保存 16 位字段；有符号值以二补码存储。 */
static void put16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
}

/** @brief 以小端顺序保存 32 位协议值。 */
static void put32(uint8_t *p, uint32_t v)
{
    put16(p, (uint16_t)v);
    put16(p + 2, (uint16_t)(v >> 16));
}

/** @brief 校验全部有效步骤的小端线路字节，算法同 PC zlib.crc32。 */
static uint32_t plan_crc(void)
{
    uint32_t crc = UINT32_MAX;
    for (unsigned i = 0; i < count; ++i)
    {
        for (unsigned j = 0; j < STEP_BYTES; ++j)
        {
            crc ^= steps[i][j];
            for (unsigned bit = 0; bit < 8; ++bit)
                crc = (crc >> 1) ^ ((0u - (crc & 1u)) & 0xedb88320u);
        }
    }
    return ~crc;
}

/** @brief 根据持久化槽恢复可读状态；已保存的路线只能下载。 */
void route_runner_init(void)
{
    reason = WHY_NONE;
    status_id = 0;
    had_output = false;
    count = 0;
    duration_ms = 0;
    prepared = entered = stop_requested = field_plan = false;
    // 旧日志或介质故障独立上报；路线可在无记录模式通过原有预检。
    (void)run_store_init();
    run_store_info_t saved = run_store_info();
    id = saved.id;
    status_id = saved.state == RUN_STORE_EMPTY ? 0 : id;
    reason = saved.state == RUN_STORE_READY ? WHY_RECOVERED :
             saved.state == RUN_STORE_EMPTY ? WHY_NONE : WHY_LOG;
    state = saved.state == RUN_STORE_READY ? READY : EMPTY;
}

/** @brief 路线任务结束本轮；在驱动临界区裁决首个撤销者，再通知记录器。 */
static uint8_t release_for_end(uint8_t why)
{
    motor_route_end_t end = motor_route_release();
    if (end == MOTOR_ROUTE_STOPPED)
        why = WHY_STOP;
    else if (end == MOTOR_ROUTE_LOST)
        why = WHY_DRIVE;
    if (why == WHY_STOP)
        sample_log_stop(); // 即使 KEY1 的邮箱命令尚未调度，本轮尾帧及封存标志仍一致。
    return why;
}

/** @brief 立即交还电机，封存一轮完整或中断的记录；车载任务独占。 */
static void finish(bool partial)
{
    reason = release_for_end(reason);
    state = sample_log_finish(partial) ? READY : FAULT;
    prepared = false;
}

/** @brief 按索引装载单步；对相同重发返回成功，对替换及覆盖未取日志的请求报错。 */
static uint8_t stage(uint32_t requested, uint32_t idx, const uint8_t *data)
{
    if (!requested || idx >= PLAN_LIMIT)
        return INVALID;
    bool idle = state == EMPTY || state == READY || state == FAULT;
    if ((!idle && state != STAGED) || run_store_tf_pending())
        return BUSY;
    if (state == STAGED && field_plan)
        return BUSY;
    if (idle && requested <= run_store_watermark())
        return WRONG_RUN;
    if (state == STAGED && requested != id)
        return WRONG_RUN;
    if (idx < count)
        return memcmp(steps[idx], data, STEP_BYTES) == 0 ? OK : INVALID;
    int16_t l = (int16_t)get16(data), r = (int16_t)get16(data + 2);
    uint16_t ms = get16(data + 4);
    int16_t turn = (int16_t)get16(data + 6);
    if (idx != count || !ms || duration_ms + ms > TIME_LIMIT_MS ||
        turn < -18000 || turn > 18000 || (turn && (!l || l != r)) ||
        l < -MAX_DUTY || l > MAX_DUTY || r < -MAX_DUTY || r > MAX_DUTY)
        return INVALID;
    memcpy(steps[count++], data, STEP_BYTES);
    field_plan = false;
    duration_ms += ms;
    id = requested;
    state = STAGED;
    return OK;
}

/** @brief 按协议 v1 暂存只读内置路线；此操作不领取电机，不覆盖未上传轮次。 */
static uint8_t stage_field(uint32_t requested, uint32_t version, const uint8_t *reserved, uint8_t *body)
{
    static const uint8_t zero[12] = {0};
    if (!requested || version != FIELD5_VERSION || memcmp(reserved, zero, sizeof zero))
        return INVALID;
    bool idle = state == EMPTY || state == READY || state == FAULT;
    if (idle && requested <= run_store_watermark())
        return WRONG_RUN;
    if (!idle && !(state == STAGED && field_plan && id == requested))
        return BUSY;
    uint8_t media = sample_log_media_state();
    if (run_store_tf_pending() || (media != SAMPLE_MEDIA_READY && media != SAMPLE_MEDIA_ABSENT &&
                                   media != SAMPLE_MEDIA_FULL))
    {
        // 有卡却不能完整开档，尚未领取驱动。下次 START 重新探卡，可在归档后解除。
        reason = WHY_LOG;
        status_id = requested;
        had_output = false;
        state = FAULT;
        return run_store_tf_pending() ? BUSY : IO_ERROR;
    }
    id = requested;
    count = FIELD5_STEPS;
    state = STAGED;
    field_plan = true;
    duration_ms = 0;
    for (unsigned i = 0; i < count; ++i)
    {
        const field5_leg_t *leg = &field5_plan[i];
        int16_t l = leg->turn_cdeg > 0 ? 150 : -150;
        put16(steps[i], leg->turn_cdeg ? l : MAX_DUTY);
        put16(steps[i]+2, leg->turn_cdeg ? -l : MAX_DUTY);
        put16(steps[i]+4, leg->slot_ms);
        put16(steps[i]+6, leg->turn_cdeg);
        duration_ms += leg->slot_ms;
    }
    body[0] = count;
    put32(body + 1, plan_crc());
    return OK;
}

static void local_command(const uint8_t req[22], uint8_t reply[22], uint32_t generation)
{
    uint32_t requested = get32(req + 2), arg = get32(req + 6);
    uint8_t *body = reply + 7;
    run_store_info_t saved = run_store_info();
    memset(reply, 0, 22);
    memcpy(reply, req, 6);
    if (req[0] == STATUS)
    {
        // Flash 瞬态故障只在停车后重读一次，允许重连提取有效前缀，不重新执行路线。
        if (state == FAULT && !recovery_attempted && !motor_route_owned())
        {
            recovery_attempted = true;
            route_runner_init();
            saved = run_store_info();
        }
        // id=0 用于刚连上的电脑发现车上唯一一轮数据。
        put32(reply + 2, id);
        body[0] = state;
        body[1] = saved.partial;
        put32(body + 2, saved.size <= UINT32_MAX ? (uint32_t)saved.size : UINT32_MAX); /* 旧32位诊断。 */
        put32(body + 6, saved.crc);
        body[10] = count;
        if (requested && requested != id)
            reply[6] = WRONG_RUN;
        return;
    }
    if (req[0] == STEP)
    {
        if (state != STAGED && !route_runner_active() && arg == 0u)
            (void)run_store_refresh();
        reply[6] = stage(requested, arg, req + 10);
        return;
    }
    if (req[0] == FIELD_PLAN)
    {
        if (state != STAGED && !route_runner_active())
            (void)run_store_refresh();
        reply[6] = stage_field(requested, arg, req + 10, body);
        return;
    }
    if (!requested || requested != id)
    {
        reply[6] = WRONG_RUN;
        return;
    }
    switch (req[0])
    {
    case START:
        // 同一运行的 START 确认丢失时，只重发结果；不会重新初始化路线。
        if (!count || arg != count || get32(req + 10) != plan_crc())
            reply[6] = INVALID;
        else if (state == STAGED)
        {
            // 接受 START 时即持有静止的电机；此后的全零停车不能被准备任务覆盖。
            if (!motor_route_claim(generation))
            {
                reply[6] = generation == motor_stop_generation() ? BUSY : INVALID;
                break;
            }
            prepared = false;
            stop_requested = false;
            recovery_attempted = false;
            still_samples = 0;
            reason = WHY_NONE;
            status_id = id;
            had_output = false;
            run_store_note_id(id);
            state = PREPARING;
        }
        else if (state != PREPARING && state != RUNNING && state != READY)
            reply[6] = BUSY;
        break;
    case READ_LOG:
        if (state != READY)
            reply[6] = BUSY;
        else if (saved.medium == RUN_MEDIA_TF || arg >= saved.size)
            reply[6] = INVALID;
        else
        {
            uint32_t remaining = saved.size - arg;
            put32(body, arg);
            if (!run_store_read(id, arg, body + 4, remaining < CHUNK ? (uint8_t)remaining : CHUNK))
            {
                state = FAULT;
                reply[6] = IO_ERROR;
            }
        }
        break;
    case COMMIT:
        if (state != READY)
            reply[6] = BUSY;
        else if (saved.medium == RUN_MEDIA_TF || arg != saved.size || get32(req + 10) != saved.crc)
            reply[6] = INVALID;
        else if (!run_store_delete(id, arg, saved.crc))
        {
            state = FAULT;
            reply[6] = IO_ERROR;
        }
        else
        {
            state = EMPTY;
            count = duration_ms = 0;
            id = run_store_info().id;
        }
        break;
    case STOP:
        if (route_runner_active())
            reason = WHY_STOP;
        if (state == RUNNING)
        {
            reason = release_for_end(WHY_STOP); // 立即撤驱动，同时保留可能先发生的租期失效。
            stop_requested = true;
        }
        else if (state == PREPARING && prepared)
        {
            finish(true);
        }
        else if (state == STAGED || state == PREPARING)
        {
            if (state == PREPARING)
                motor_route_release();
            state = EMPTY;
            count = duration_ms = 0;
            id = run_store_info().id;
        }
        break;
    default:
        reply[6] = INVALID;
    }
}

uint32_t route_runner_drive_id(void)
{
    return id; // stage_field 先选定实际轮号，之后 motor_route_claim 才发布持权。
}

void route_runner_command(const uint8_t req[22], uint8_t reply[22], uint32_t generation)
{
    enum { PRESET_START = 8, PRESET_STOP = 9 }; // nrf-link.md §3.2
    static uint32_t accepted_id; // 本次上电已受理的最大轮号，覆盖 Flash 开始记录前的停车窗口。
    if (req[0] != PRESET_START && req[0] != PRESET_STOP)
    {
        local_command(req, reply, generation);
        return;
    }
    static const uint8_t reserved[16] = {0};
    uint32_t requested = get32(req + 2);
    memset(reply, 0, 22);
    memcpy(reply, req, 6);
    if (memcmp(req + 6, reserved, sizeof reserved))
    {
        reply[6] = INVALID;
        return;
    }
    // 在接受 START 前静止探卡一次；后续整轮使用这个选择，绝不因热插入中途开档。
    if (req[0] == PRESET_START && !route_runner_active() && (!requested || requested > accepted_id))
        (void)run_store_refresh();
    if (!requested)
    {
        // 物理按键与无线 STOP 均可停止当前轮；无线层禁止轮号 0 的 START。
        if (req[0] == PRESET_STOP)
        {
            if (!route_runner_active())
                return;
            requested = id;
        }
        else
        {
            if (route_runner_active())
                return;
            uint32_t watermark = run_store_watermark();
            if (accepted_id > watermark)
                watermark = accepted_id;
            if (watermark == UINT32_MAX)
            {
                reply[6] = WRONG_RUN;
                return;
            }
            requested = watermark + 1u;
        }
    }
    if (req[0] == PRESET_START && requested == accepted_id)
        return;
    if (req[0] == PRESET_STOP && requested == accepted_id && !route_runner_active())
        return;

    uint8_t local[22] = {0}, result[22];
    put32(local + 2, requested);
    if (req[0] == PRESET_START)
    {
        if (requested < accepted_id)
        {
            reply[6] = WRONG_RUN;
            return;
        }
        // 仅装载固件表，参数和 CRC 均在车内产生。占用的记录槽由 stage_field 拒绝。
        reply[6] = stage_field(requested, FIELD5_VERSION, reserved, result);
        if (reply[6] != OK)
            return;
        local[0] = START;
        put32(local + 6, count);
        put32(local + 10, plan_crc());
    }
    else
        local[0] = STOP;
    local_command(local, result, generation);
    reply[6] = result[6];
    if (req[0] == PRESET_START)
    {
        if (reply[6] == OK)
            accepted_id = requested;
        else if (state == STAGED)
        {
            // 电机未认领，不留下只可由旧分步协议取消的暂存路线。
            state = EMPTY;
            count = duration_ms = 0;
            id = run_store_info().id;
        }
    }
}

/** @brief 写入一帧 64 字节现场快照；elapsed 为实测毫秒，final 标记结束前后的输出。 */
static bool record(uint32_t elapsed, const route_feedback_t *f, bool final)
{
    uint8_t b[SAMPLE_BYTES] = {0};
    const uint8_t *s = steps[current];
    put32(b, elapsed);
    b[4] = current;
    b[5] = f->hwt_valid | (f->imu_valid << 1) |
           ((get16(s) != 0 && get16(s) == get16(s + 2) && !get16(s + 6)) << 2) | (final << 3);
    put16(b + 6, 1); // 数据格式版本。
    put32(b + 8, f->enc[0]);
    put32(b + 12, f->enc[1]);
    put32(b + 16, f->hwt_ms);
    put16(b + 20, f->yaw_cdeg);
    put16(b + 22, target);
    put32(b + 24, f->wz_mdps);
    put32(b + 28, f->imu_us);
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        put32(b + 32 + 4 * axis, f->acc_mg[axis]);
        put32(b + 44 + 4 * axis, f->gyro_mdps[axis]);
    }
    memcpy(b + 56, s, 4);
    put16(b + 60, left);
    put16(b + 62, right);
    return sample_log_route(b);
}

/** @brief 先撤双轮驱动，再保留触发中止时的传感器现场；即使 Flash 失败也保持停车。 */
static void abort_with_sample(uint32_t elapsed, const route_feedback_t *f, uint8_t why)
{
    reason = release_for_end(why);
    left = right = 0;
    (void)record(elapsed, f, true);
    state = sample_log_finish(true) ? READY : FAULT;
    prepared = false;
}

bool route_runner_active(void)
{
    return state == PREPARING || state == RUNNING;
}

void route_runner_tick(uint32_t now, bool debug, const route_feedback_t *f)
{
    if (!debug)
    {
        // 物理按键锁存优先；禁止以后重新启动暂存的开发路线。
        if (state == RUNNING)
            abort_with_sample(now - started_ms, f, WHY_INHIBITED);
        else if (state == PREPARING && prepared)
            finish(true);
        else if (state == STAGED || state == PREPARING)
        {
            if (state == PREPARING)
                motor_route_release();
            state = EMPTY;
            count = duration_ms = 0;
            id = run_store_info().id;
        }
        return;
    }
    if (state == PREPARING)
    {
        if (!prepared)
        {
            // 写好掉电恢复头；打开记录时始终滑行，无法访问存储则释放占用。
            params_wait_store_idle();
            prepared = sample_log_begin(id);
            if (!prepared)
            {
                reason = WHY_LOG;
                motor_route_release();
                state = FAULT;
            }
            return;
        }
        // 原路线要求三份连续编码器读数相同；在两次 50 ms 间隔也检查是否仍在运动。
        if (!motor_route_owned() || !f->selftest_passed || !f->hwt_valid || !f->imu_valid ||
            (still_samples && memcmp(still_counts, f->enc, sizeof still_counts) != 0))
        {
            reason = !motor_route_owned() ? WHY_DRIVE : !f->selftest_passed ? WHY_SELFTEST :
                     !f->hwt_valid ? WHY_HEADING : !f->imu_valid ? WHY_IMU : WHY_ROLLING;
            finish(true);
            return;
        }
        if (still_samples && now - still_time < SAMPLE_MS)
            return;
        memcpy(still_counts, f->enc, sizeof still_counts);
        still_time = now;
        if (++still_samples < 3)
            return;
        current = 0;
        end_ms = get16(steps[0] + 4);
        started_ms = now;
        next_sample_ms = 0;
        segment_heading = f->yaw_cdeg;
        feedback_time = now;
        previous_feedback = *f;
        if (field_plan)
            field5_begin(f);
        entered = false;
        state = RUNNING;
    }
    if (state != RUNNING)
        return;
    uint32_t elapsed = now - started_ms;
    if (stop_requested || !motor_route_owned())
    {
        abort_with_sample(elapsed, f, stop_requested ? reason : WHY_DRIVE);
        return;
    }
    // 自定义路线也在施加驱动和段末验收前筛掉不连续的轮程与航向；field5 在积分时做同一检查。
    if (!field_plan)
    {
        float dl, dr;
        if (!route_feedback_delta(&previous_feedback, f, now - feedback_time, &dl, &dr))
        {
            abort_with_sample(elapsed, f, WHY_FEEDBACK);
            return;
        }
        previous_feedback = *f;
    }
    if (elapsed >= end_ms)
    {
        // 截止时先核对当前测量与静止窗口；未到位就结束本轮，不能盲切下一段。
        if (field_plan && (!field5_update(current, field5_plan[current].slot_ms, f, &target, &left, &right) ||
                           !field5_reached()))
        {
            abort_with_sample(elapsed, f, WHY_TARGET);
            return;
        }
        if (current + 1 == count)
        {
            // 先滑行再写尾帧，Flash 延时不延长末段驱动。
            if (!field_plan)
                target = wrap_heading(segment_heading + (int16_t)get16(steps[current] + 6));
            reason = release_for_end(WHY_COMPLETE);
            left = right = 0;
            bool tracked = get16(steps[current]) != 0 && get16(steps[current]) == get16(steps[current] + 2);
            int16_t error = wrap_heading((int32_t)target - f->yaw_cdeg);
            bool missed = tracked && (!f->hwt_valid || error > HEADING_ABORT_CDEG || error < -HEADING_ABORT_CDEG);
            bool logged = record(elapsed, f, true);
            if (reason == WHY_COMPLETE)
                reason = !logged ? WHY_LOG : missed ? WHY_TARGET : WHY_COMPLETE;
            state = sample_log_finish(reason != WHY_COMPLETE) ? READY : FAULT;
            return;
        }
        // 连续弧线的下一段沿用计划中的累计目标，避免把已产生的偏航当成新的零点。
        bool tracked = get16(steps[current]) != 0 && get16(steps[current]) == get16(steps[current] + 2);
        segment_heading = tracked ? wrap_heading(segment_heading + (int16_t)get16(steps[current] + 6))
                                  : f->yaw_cdeg;
        ++current;
        end_ms += get16(steps[current] + 4);
        if (elapsed >= end_ms)
        {
            // 一整段都错过说明控制任务已失约，不能补跑已过期的动作。
            abort_with_sample(elapsed, f, WHY_DEADLINE);
            return;
        }
        entered = false;
    }
    const uint8_t *s = steps[current];
    left = (int16_t)get16(s);
    right = (int16_t)get16(s + 2);
    if (!entered && !motor_route_begin_segment((uint16_t)(end_ms - elapsed)))
    {
        abort_with_sample(elapsed, f, WHY_DRIVE);
        return;
    }
    uint16_t dt_ms = (uint16_t)(now - feedback_time);
    feedback_time = now;
    if (!entered)
        heading_state = (route_heading_state_t){0};
    if (field_plan)
    {
        if (!entered)
            field5_enter(current, f);
        uint32_t phase = field5_plan[current].slot_ms - (end_ms - elapsed);
        if (!field5_update(current, phase, f, &target, &left, &right))
        {
            abort_with_sample(elapsed, f, WHY_FEEDBACK);
            return;
        }
    }
    else if (left && left == right)
    {
        // 固定段末时刻，目标航向按段内已过时间线性变化，直行的角增量为零。
        uint16_t ms = get16(s + 4);
        int16_t turn = (int16_t)get16(s + 6);
        uint32_t phase = ms - (end_ms - elapsed);
        target = wrap_heading(segment_heading + (int32_t)((int64_t)turn * phase / ms));
        int16_t error = wrap_heading((int32_t)target - f->yaw_cdeg);
        if (!f->hwt_valid || error > HEADING_ABORT_CDEG || error < -HEADING_ABORT_CDEG)
        {
            abort_with_sample(elapsed, f, WHY_HEADING);
            return;
        }
        route_control_heading_step(&heading_state, left, target, f->yaw_cdeg, (int32_t)turn * 10000 / ms,
                                   route_feedback_rate(f), dt_ms, &left, &right);
    }
    if (!motor_route_apply(left, right, LEASE_MS))
    {
        abort_with_sample(elapsed, f, WHY_DRIVE);
        return;
    }
    had_output = true; // 已通过全部预检并且驱动接受本段输出。
    if (!entered || elapsed >= next_sample_ms)
    {
        if (!record(elapsed, f, false))
        {
            reason = WHY_LOG;
            finish(true);
            return;
        }
        // 对齐路线起点的 50 ms 网格；错过的时隙由真实时间戳体现，不伪造过去的样本。
        next_sample_ms = (elapsed / SAMPLE_MS + 1u) * SAMPLE_MS;
    }
    entered = true;
}
