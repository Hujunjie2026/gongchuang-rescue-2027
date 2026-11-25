/** @file route_test.c @brief 开发路线独立任务，接收协议见 Docs/protocols/nrf-link.md §3.2。 */
#include "route_test.h"
#include "run_archive_cmd.h"
#include "route_runner.h"
#include "motor.h"
#include "nrf_msg.h"
#include "encoder.h"
#include "hwt101.h"
#include "main.h"
#include "selftest.h"
#include "sensors.h"
#include "time_us.h"
#include "cmsis_os.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>

enum { REQUEST_BYTES = NRF_ROUTE_LEN, PERIOD_MS = 10, START_TTL_MS = 5 * PERIOD_MS, REPLY_STATUS = 6,
       ROUTE_OK = 0, ROUTE_INVALID = 2, ROUTE_WRONG_RUN = 3 };
static route_status_t published_status;
static StaticTask_t task_cb;
static StackType_t task_stack[640];
/* 每类无线事务独立保留到取走回执；运行任务是唯一的领取方。 */
typedef enum { SLOT_EMPTY, SLOT_QUEUED, SLOT_CLAIMED, SLOT_REPLY } slot_state_t;
typedef struct {
    uint8_t bytes[REQUEST_BYTES];
    slot_state_t state;
} control_slot_t;
static control_slot_t wireless_start, wireless_stop;
static uint32_t start_generation, start_ms;
static uint32_t last_cancelled_id; /**< 同次上电最近一次实际取消的无线 START，用于 STOP 丢回执重试。 */
static bool stop_cancelled_claim; /**< 已经使领取中的 START 换代；runner 可尚未分配轮号。 */
static uint8_t key_op;
static uint32_t key_generation, key_ms;
static bool key_stop_held = true; /**< 上电先等 KEY1 稳定松开。 */
static uint32_t active_id; /**< 路线任务发布的活动轮号，独立于排队 START 的轮号。 */
/* CLI 持有缓冲直到归档操作完成；非空同时表示等待服务或 I/O 执行中。 */
static archive_request_t *maintenance;
static bool control_claimed; /* 含 KEY0 已领取、启动轮号尚未分配的窗口。 */

/** @brief 仅在任务临界区读取；只读归档只借用没有控制事务的空闲节拍。 */
static bool controls_pending(void)
{
    return control_claimed || active_id || key_op || motor_route_owned() ||
           wireless_start.state == SLOT_QUEUED || wireless_stop.state == SLOT_QUEUED;
}

/** @brief 读取固定 22 B 启停消息的 u32 小端轮号。0 为通配，只读，可重入。 */
static uint32_t request_id(const uint8_t request[REQUEST_BYTES])
{
    return request[2] | ((uint32_t)request[3] << 8) | ((uint32_t)request[4] << 16) |
           ((uint32_t)request[5] << 24);
}

/** @brief 在任务临界区取消一笔无线 START，保留原标签与轮号并同步防重放水位。 */
static void cancel_wireless_start(void)
{
    last_cancelled_id = request_id(wireless_start.bytes);
    run_store_note_id(last_cancelled_id);
    wireless_start.bytes[REPLY_STATUS] = ROUTE_INVALID;
    wireless_start.state = SLOT_REPLY;
}

/** @brief 在任务临界区判断维护、实体键或正在处理的无线停车是否禁止新 START。 */
static bool start_inhibited(void)
{
    return (maintenance && maintenance->op == ARCHIVE_COMMIT) || key_stop_held || key_op == NRF_PRESET_STOP ||
           wireless_stop.state == SLOT_QUEUED || wireless_stop.state == SLOT_CLAIMED;
}

void route_test_key_stop(bool held)
{
    taskENTER_CRITICAL();
    motor_route_stop_hold(held); // 与邮箱换代原子，立即撤驱动，不等待 Flash 或路线任务。
    if (held && !key_stop_held)
    {
        key_op = NRF_PRESET_STOP;
        if (wireless_start.state == SLOT_QUEUED || wireless_start.state == SLOT_CLAIMED)
            cancel_wireless_start(); // KEY1 换代与原事务 INVALID 在同一临界区。
    }
    key_stop_held = held; // 上电的默认禁启没有对应运行，不能留下阻挡首次启动的假 STOP。
    taskEXIT_CRITICAL();
}

void route_test_key_start(void)
{
    taskENTER_CRITICAL();
    // 已经预检或运行时不留下可在本轮结束后执行的新 START。
    if (!start_inhibited() && !key_op && !active_id && !motor_route_owned())
    {
        key_op = NRF_PRESET_START;
        key_generation = motor_stop_generation();
        key_ms = osKernelGetTickCount();
    }
    taskEXIT_CRITICAL();
}

bool route_test_maintenance(archive_request_t *request)
{
    taskENTER_CRITICAL();
    bool destructive = request->op == ARCHIVE_COMMIT;
    bool available = !maintenance && (destructive || !controls_pending());
    if (available)
    {
        maintenance = request;
        // 先前排队的请求也不能跨过此次维护；单一 worker 已领取的动作先于维护执行。
        if (destructive && key_op == NRF_PRESET_START)
            key_op = 0;
        if (destructive && wireless_start.state == SLOT_QUEUED)
            cancel_wireless_start();
    }
    taskEXIT_CRITICAL();
    if (!available)
        return false;

    // 同步借用调用者的缓冲，擦除跨多个节拍时也不会留下失效的请求地址。
    for (;;)
    {
        taskENTER_CRITICAL();
        bool done = maintenance != request;
        taskEXIT_CRITICAL();
        if (done)
            return true;
        osDelay(1u);
    }
}

/** @brief 由路线任务每个节拍领取至多一笔维护，Flash 操作在临界区外执行。 */
static void service_maintenance(void)
{
    taskENTER_CRITICAL();
    archive_request_t *request = maintenance;
    if (request && request->op != ARCHIVE_COMMIT && controls_pending())
    {
        // 查询排队后到达的启动优先；把 BUSY 交还 CLI，下一拍先处理控制。
        request->error = "BUSY";
        maintenance = NULL;
        request = NULL;
    }
    taskEXIT_CRITICAL();
    if (request != NULL)
    {
        run_archive_service(request);
        taskENTER_CRITICAL();
        maintenance = NULL;
        taskEXIT_CRITICAL();
    }
}

bool route_test_request(const uint8_t request[22])
{
    uint32_t id = request_id(request);
    taskENTER_CRITICAL();
    bool accepted = false;
    if (request[0] == NRF_PRESET_START && wireless_start.state == SLOT_EMPTY)
    {
        memcpy(wireless_start.bytes, request, REQUEST_BYTES);
        wireless_start.state = SLOT_QUEUED;
        start_generation = motor_stop_generation();
        start_ms = osKernelGetTickCount();
        if (start_inhibited())
            cancel_wireless_start(); // 立即返回拒绝回执，释放按键或结束维护不会恢复该事务。
        accepted = true;
    }
    else if (request[0] == NRF_PRESET_STOP)
    {
        bool start_pending = wireless_start.state == SLOT_QUEUED || wireless_start.state == SLOT_CLAIMED;
        bool matches_start = wireless_start.state != SLOT_EMPTY && id == request_id(wireless_start.bytes);
        // KEY0 的轮号在 runner 内分配。领取驱动后立即以真实所有者为准，覆盖尚未发布状态的间隙。
        uint32_t current = motor_route_owned() ? route_runner_drive_id() : active_id;
        bool matches_active = id != 0 && id == current;
        bool cancel_start = start_pending && (!id || matches_active || matches_start);
        // 已领取的无线 B 可在探卡后认领驱动；仅当没有其他活动轮时对 B 换代。
        bool claiming = wireless_start.state == SLOT_CLAIMED && matches_start && !current;
        if (!id || matches_active || claiming)
        {
            motor_stop_all(); // 优先撤驱动，独立于回执是否已取及维护是否阻塞。
            if (key_op == NRF_PRESET_START)
                key_op = 0;
            if (wireless_stop.state != SLOT_EMPTY)
                key_op = NRF_PRESET_STOP; // 保留上一笔回执；下拍先结束刚撤销的轮，期间禁止启动。
        }
        if (cancel_start)
        {
            cancel_wireless_start(); // 即使另一个 STOP 的回执尚未取，B 也不能越过此次停车。
            if (key_op == NRF_PRESET_START)
                key_op = 0; // 同时排队的按键启动不能在无线 START 被撤销后补发。
        }
        if (wireless_stop.state == SLOT_EMPTY)
        {
            memcpy(wireless_stop.bytes, request, REQUEST_BYTES);
            wireless_stop.state = SLOT_QUEUED;
            stop_cancelled_claim = claiming;
            if (cancel_start && matches_start && !matches_active && !claiming)
                wireless_stop.state = SLOT_REPLY; // 只撤销已排队的 B；A 的运行状态保持原样。
            else if (id && id == last_cancelled_id && !matches_active && !cancel_start)
                wireless_stop.state = SLOT_REPLY; // B 已撤销，只确认精确轮号；其他在途 START 保留。
            else if (start_pending && !cancel_start && current)
            {
                // 已知活动轮和等候轮均不匹配，直接回复，无需占用 B 的调度节拍。
                wireless_stop.bytes[REPLY_STATUS] = ROUTE_WRONG_RUN;
                wireless_stop.state = SLOT_REPLY;
            }
            accepted = true;
        }
    }
    taskEXIT_CRITICAL();
    return accepted;
}

bool route_test_reply(uint8_t response[22])
{
    taskENTER_CRITICAL();
    // STOP 先回；失效的 START 在自己的槽里，晚到的 worker 不能改写它。
    control_slot_t *slot = wireless_stop.state == SLOT_REPLY ? &wireless_stop : &wireless_start;
    bool ready = slot->state == SLOT_REPLY;
    if (ready)
    {
        memcpy(response, slot->bytes, REQUEST_BYTES);
        slot->state = SLOT_EMPTY;
    }
    taskEXIT_CRITICAL();
    return ready;
}

/** @brief 任务读取只读快照；传感器离线或超过 150 ms 标无效，保留原始计数与单位。 */
static void feedback(route_feedback_t *f)
{
    f->selftest_passed = selftest_last_result() == SELFTEST_PASS;
    encoder_get_totals(f->enc);
    // 采集任务持锁时读快照可能暂时失败；沿用上次实收的时间戳，绝不延长数据寿命。
    bool received = hwt101_latest(&f->hwt_ms, &f->yaw_cdeg, &f->wz_mdps);
    bool have_hwt = received || f->hwt_valid;
    imu_sample_t imu;
    f->imu_valid = false;
    f->rate_pair_fresh = false;
    if (imu_get(&imu))
    {
        uint32_t age_us = time_us() - imu.t_us;
        f->imu_valid = age_us <= ROUTE_FRESH_MS * 1000u;
        f->rate_pair_fresh = age_us <= ROUTE_PAIR_MS * 1000u;
        f->imu_us = imu.t_us;
        memcpy(f->acc_mg, imu.acc_mg, sizeof f->acc_mg);
        memcpy(f->gyro_mdps, imu.gyr_mdps, sizeof f->gyro_mdps);
    }
    // 两个时钟分别算年龄；读完可能阻塞的 IMU 缓存后再判 HWT，不能直接相减两种时基。
    uint32_t hwt_age = osKernelGetTickCount() - f->hwt_ms;
    f->hwt_valid = have_hwt && hwt_age <= ROUTE_FRESH_MS;
    f->rate_pair_fresh &= f->hwt_valid && hwt_age <= ROUTE_PAIR_MS;
}

/** @brief 路线任务每拍受理一项启停。临界区只交换请求；预检及 Flash 操作在区外。 */
static void service_controls(void)
{
    uint8_t request[REQUEST_BYTES] = {0}, reply[REQUEST_BYTES] = {0};
    taskENTER_CRITICAL();
    control_slot_t *slot = NULL;
    uint32_t generation = 0;
    if (key_op == NRF_PRESET_STOP)
    {
        request[0] = key_op;
        key_op = 0;
    }
    else if (wireless_stop.state == SLOT_QUEUED)
        slot = &wireless_stop;
    else if (wireless_start.state == SLOT_QUEUED)
    {
        // 两种 START 只存活五个 10 ms 周期；无符号毫秒差允许 tick 回绕。
        if (start_inhibited() || osKernelGetTickCount() - start_ms >= START_TTL_MS ||
            motor_stop_generation() != start_generation)
            cancel_wireless_start();
        else
        {
            slot = &wireless_start;
            generation = start_generation;
        }
    }
    else if (key_op == NRF_PRESET_START)
    {
        if (!start_inhibited() && osKernelGetTickCount() - key_ms < START_TTL_MS &&
            motor_stop_generation() == key_generation)
        {
            request[0] = key_op;
            generation = key_generation;
        }
        key_op = 0;
    }
    if (slot)
    {
        memcpy(request, slot->bytes, REQUEST_BYTES);
        slot->state = SLOT_CLAIMED;
    }
    control_claimed = request[0] != 0;
    taskEXIT_CRITICAL();
    if (!request[0])
        return;

    // 单一任务执行预检及 Flash I/O。停车可在区外抢占，并使旧代数无法认领驱动。
    route_runner_command(request, reply, generation);
    taskENTER_CRITICAL();
    control_claimed = false;
    active_id = route_runner_active() ? route_runner_status().run_id : 0;
    if (!slot && request[0] == NRF_PRESET_START && active_id &&
        wireless_stop.state == SLOT_QUEUED && request_id(wireless_stop.bytes) == active_id)
    {
        // 定向 STOP 在 KEY0 分配轮号之前到达；此处首次能匹配，必须早于预检 I/O 和首拍输出。
        if (motor_route_owned())
            motor_stop_all();
        if (wireless_start.state == SLOT_QUEUED)
            cancel_wireless_start();
    }
    if (slot == &wireless_start && slot->state == SLOT_CLAIMED &&
        generation != motor_stop_generation() && !motor_route_owned())
        cancel_wireless_start(); // 包括电机层独立撤销、worker 正在执行 START 的窗口。
    if (slot && slot->state == SLOT_CLAIMED)
    {
        if (slot == &wireless_stop && stop_cancelled_claim && reply[REPLY_STATUS] == ROUTE_WRONG_RUN)
            reply[REPLY_STATUS] = ROUTE_OK; // 同轮在领取窗口被撤销，实际没有启动。
        memcpy(slot->bytes, reply, REQUEST_BYTES);
        slot->state = SLOT_REPLY;
        if (slot == &wireless_start && reply[REPLY_STATUS] == ROUTE_OK && key_op == NRF_PRESET_START)
            key_op = 0; // 两个来源同时启动只执行一次。
    }
    taskEXIT_CRITICAL();
}

/** @brief 每次处理至多一个请求；Flash 访问和运动均在任务上下文，与无线中断独立。 */
static void runner_task(void *unused)
{
    (void)unused;
    route_runner_init();
    route_feedback_t f = {0};
    uint32_t next_tick = osKernelGetTickCount();
    for (;;)
    {
        service_controls();
        service_maintenance();
        if (route_runner_active())
            feedback(&f);
        else
            f.hwt_valid = false; // 两轮之间重新取得实物数据，避免毫秒回绕后误用旧帧。
        // 两种模式都运行板内预置路线；驱动租期、停车代数及 KEY1 联锁独立把关。
        route_runner_tick(osKernelGetTickCount(), true, &f);
        // 路线任务独占状态机；无线只读临界区发布的副本，不能通过 STATUS 上行查询。
        route_status_t snapshot = route_runner_status();
        snapshot.sample_ms = osKernelGetTickCount();
        taskENTER_CRITICAL();
        active_id = route_runner_active() ? snapshot.run_id : 0;
        published_status = snapshot;
        taskEXIT_CRITICAL();
        // 用绝对节拍抵消记录写入时间；若错过整个周期则跳到下个时隙，不连续空转补拍。
        uint32_t now = osKernelGetTickCount();
        next_tick += PERIOD_MS;
        if ((int32_t)(now - next_tick) >= 0)
            next_tick += ((now - next_tick) / PERIOD_MS + 1u) * PERIOD_MS;
        osDelayUntil(next_tick);
    }
}

void route_test_start(void)
{
    static const osThreadAttr_t attr = {
        .name = "route", .priority = osPriorityNormal,
        .stack_mem = task_stack, .stack_size = sizeof task_stack,
        .cb_mem = &task_cb, .cb_size = sizeof task_cb,
    };
    if (osThreadNew(runner_task, NULL, &attr) == NULL)
        Error_Handler();
}

route_status_t route_test_status(void)
{
    taskENTER_CRITICAL();
    route_status_t snapshot = published_status;
    taskEXIT_CRITICAL();
    return snapshot;
}
