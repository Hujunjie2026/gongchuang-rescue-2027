/** @file test_route_mailbox.c @brief 确定性调度路线任务、COM3、按键和无线入口，覆盖 ADR-0009 启停交错。 */
#include "unity.h"
#include "route_test.h"
#include "run_archive_cmd.h"
#include "nrf_msg.h"
#include "motor.h"
#include "encoder.h"
#include "hwt101.h"
#include "selftest.h"
#include "sensors.h"
#include "cmsis_os.h"
#include <setjmp.h>
#include <string.h>

enum { OK = 0, BUSY = 1, INVALID = 2, WRONG = 3 };
static uint8_t A, B, C; /**< 每例使用新轮号，避免前一用例的防重放凭据污染当前场景。 */
static osThreadFunc_t worker;
static jmp_buf tick_end;
static uint32_t now, generation, running, watermark;
static unsigned starts, brakes, depth;
static bool owned, held;
static void (*queued_hook)(void), (*archive_hook)(void), (*command_hook)(void), (*claimed_hook)(void);

/** @brief 运行生产路线任务的一拍；到绝对节拍等待处把控制权还给测试。 */
static void tick(void)
{
    if (setjmp(tick_end) == 0)
        worker(NULL);
}

/* CMSIS/FreeRTOS 主机调度边界。只有模拟阻塞点可切换任务。 */
void host_defer_switch(void) { ++depth; }
int host_resume_switch(void) { TEST_ASSERT_GREATER_THAN_UINT(0, depth); --depth; return 0; }
uint32_t osKernelGetTickCount(void) { return now; }
osThreadId_t osThreadNew(osThreadFunc_t fn, void *arg, const osThreadAttr_t *attr)
{
    (void)arg;
    (void)attr;
    worker = fn;
    return (osThreadId_t)&worker;
}
osStatus_t osDelayUntil(uint32_t at)
{
    (void)at;
    TEST_ASSERT_EQUAL_UINT(0, depth);
    longjmp(tick_end, 1);
}
osStatus_t osDelay(uint32_t ticks)
{
    (void)ticks;
    TEST_ASSERT_EQUAL_UINT(0, depth);
    if (queued_hook)
        queued_hook();
    tick();
    return osOK;
}
void run_archive_service(archive_request_t *request)
{
    (void)request;
    TEST_ASSERT_EQUAL_UINT(0, depth);
    if (archive_hook)
        archive_hook();
}
void run_store_note_id(uint32_t id) { if (id > watermark) watermark = id; }
void motor_stop_all(void) { ++brakes; ++generation; owned = false; }
void motor_route_stop_hold(bool level)
{
    if (level && !held)
        motor_stop_all();
    held = level;
}
uint32_t motor_stop_generation(void) { return generation; }
bool motor_route_owned(void) { return owned; }

/* runner 替身复现“撤驱动”和“处理 STOP 后结束轮次”两个独立时刻。 */
void route_runner_init(void) {}
bool route_runner_active(void) { return running != 0; }
uint32_t route_runner_drive_id(void) { TEST_ASSERT_TRUE(owned && depth); return running; }
route_status_t route_runner_status(void) { return (route_status_t){.run_id = running}; }
void route_runner_command(const uint8_t req[22], uint8_t reply[22], uint32_t gen)
{
    uint32_t id = req[2];
    memcpy(reply, req, 22);
    if (req[0] == NRF_PRESET_START)
    {
        if (command_hook)
            command_hook();
        if (gen != generation || held)
            reply[6] = INVALID;
        else if (running && id && id != running)
            reply[6] = BUSY;
        else if (!running)
        {
            running = id ? id : A;
            owned = true;
            ++starts;
            if (claimed_hook)
                claimed_hook();
        }
    }
    else if (id && id != running)
        reply[6] = WRONG;
    else
    {
        owned = false;
        running = 0;
    }
}
void route_runner_tick(uint32_t ms, bool allow, const route_feedback_t *f)
{
    (void)ms; (void)allow; (void)f;
}
selftest_result_t selftest_last_result(void) { return SELFTEST_PASS; }
void encoder_get_totals(int32_t counts[MOTOR_COUNT]) { memset(counts, 0, sizeof(int32_t) * MOTOR_COUNT); }
bool hwt101_latest(uint32_t *ms, int16_t *yaw, int32_t *rate)
{
    (void)ms; (void)yaw; (void)rate;
    return false;
}
bool imu_get(imu_sample_t *out) { (void)out; return false; }
uint32_t time_us(void) { return now * 1000u; }

/** @brief 按无线固定格式为每个 op/id 分配不同标签，以检查交错时回执归属。 */
static bool send(uint8_t op, uint8_t id)
{
    uint8_t req[22] = {op, (uint8_t)(op + id), id};
    return route_test_request(req);
}

/** @brief 消费同一批最多两件事务，检查 op、tag、id、结果以及无额外回执。 */
static void replies(int start_id, int start_rc, int stop_id, int stop_rc)
{
    uint8_t reply[22];
    while (route_test_reply(reply))
    {
        bool start = reply[0] == NRF_PRESET_START;
        TEST_ASSERT_EQUAL_UINT8(start ? NRF_PRESET_START : NRF_PRESET_STOP, reply[0]);
        TEST_ASSERT_EQUAL_INT(start ? start_id : stop_id, reply[2]);
        TEST_ASSERT_EQUAL_UINT8(reply[0] + reply[2], reply[1]);
        TEST_ASSERT_EQUAL_INT(start ? start_rc : stop_rc, reply[6]);
        if (start) start_id = -1;
        else stop_id = -1;
    }
    TEST_ASSERT_EQUAL_INT(-1, start_id);
    TEST_ASSERT_EQUAL_INT(-1, stop_id);
}
void setUp(void)
{
    uint8_t discard[22];
    queued_hook = archive_hook = command_hook = claimed_hook = NULL;
    depth = 0;
    route_test_start();
    route_test_key_stop(true);
    tick();
    tick();
    while (route_test_reply(discard)) {}
    route_test_key_stop(false);
    A = C + 1u;
    B = A + 1u;
    C = B + 1u;
    running = watermark = now = starts = brakes = 0;
    owned = false;
}
void tearDown(void) { TEST_ASSERT_EQUAL_UINT(0, depth); }

/** @brief 在 COM3 的排队或实际 I/O 窗口，从两个来源尝试启动。 */
static void attempt_starts(void)
{
    route_test_key_start();
    TEST_ASSERT_TRUE(send(NRF_PRESET_START, B));
    replies(B, INVALID, -1, 0);
}
/** @brief COM3 同步入口模拟探卡或擦除，返回后重新调度检查是否残留启动。 */
static void maintain(void)
{
    archive_request_t archive = {.op = ARCHIVE_COMMIT};
    TEST_ASSERT_TRUE(route_test_maintenance(&archive));
    tick();
    TEST_ASSERT_EQUAL_UINT(0, starts);
}
static void test_queued_maintenance(void)
{
    queued_hook = attempt_starts;
    maintain();
    TEST_ASSERT_EQUAL_UINT(B, watermark);
}
static void test_executing_maintenance(void)
{
    archive_hook = attempt_starts;
    maintain();
    TEST_ASSERT_EQUAL_UINT(B, watermark);
}
static void test_maintenance_after_both_starts(void)
{
    route_test_key_start();
    TEST_ASSERT_TRUE(send(NRF_PRESET_START, B));
    maintain();
    replies(B, INVALID, -1, 0);
    TEST_ASSERT_EQUAL_UINT(B, watermark);
}
/** @brief 查询已入邮箱后无线启动仍能抢占，查询返回 BUSY，不触发取消水位。 */
static void queue_start(void) { TEST_ASSERT_TRUE(send(NRF_PRESET_START, B)); }
static void test_read_yields_to_wireless(void)
{
    archive_request_t query = {.op = ARCHIVE_NEXT};
    queued_hook = queue_start;
    TEST_ASSERT_TRUE(route_test_maintenance(&query));
    TEST_ASSERT_EQUAL_STRING("BUSY", query.error);
    replies(B, OK, -1, 0);
    TEST_ASSERT_EQUAL_UINT(B, running);
    TEST_ASSERT_EQUAL_UINT(0, watermark);
    TEST_ASSERT_FALSE(route_test_maintenance(&query));
}

/** @brief 已排队或正在领取 KEY0 时 STATUS 快速退出，未看到轮号的间隙也不拦启动。 */
static void poll_during_start(void)
{
    archive_request_t query = {.op = ARCHIVE_STATUS};
    TEST_ASSERT_FALSE(route_test_maintenance(&query));
}
static void test_read_yields_to_key(void)
{
    route_test_key_start();
    poll_during_start();
    command_hook = poll_during_start;
    tick();
    TEST_ASSERT_EQUAL_UINT(A, running);
    TEST_ASSERT_EQUAL_UINT(1, starts);
}

/** @brief 在只读介质访问区外排入的 START，查询完成后仍按原接收时刻/代数处理。 */
static void test_start_during_read(void)
{
    archive_hook = queue_start;
    archive_request_t query = {.op = ARCHIVE_EXPORT};
    TEST_ASSERT_TRUE(route_test_maintenance(&query));
    TEST_ASSERT_NULL(query.error);
    tick();
    replies(B, OK, -1, 0);
    TEST_ASSERT_EQUAL_UINT(B, running);
}

/** @brief 慢读中到达的 START 达到原 TTL 后失效，完成 I/O 不刷新其接收时间。 */
static void late_read(void)
{
    queue_start();
    route_test_key_start();
    now += 50u;
}
static void test_late_start_during_read(void)
{
    archive_hook = late_read;
    archive_request_t query = {.op = ARCHIVE_INFO};
    TEST_ASSERT_TRUE(route_test_maintenance(&query));
    tick();
    tick();
    replies(B, INVALID, -1, 0);
    TEST_ASSERT_EQUAL_UINT(B, watermark);
    TEST_ASSERT_EQUAL_UINT(0, starts);
}

static void test_start_ttl_and_tick_wrap(void)
{
    now = UINT32_MAX - 20u;
    TEST_ASSERT_TRUE(send(NRF_PRESET_START, B));
    route_test_key_start();
    now += 50u;
    tick();
    tick();
    replies(B, INVALID, -1, 0);
    TEST_ASSERT_EQUAL_UINT(0, starts);
    TEST_ASSERT_EQUAL_UINT(B, watermark);
    now = UINT32_MAX - 12u;
    TEST_ASSERT_TRUE(send(NRF_PRESET_START, C));
    now += 49u;
    tick();
    replies(C, OK, -1, 0);
    TEST_ASSERT_EQUAL_UINT(C, running);
}
/** @brief 建立 A 已驱动且 B 正等待的交错，STOP 返回时先观察物理驱动，再调度任务。 */
static void queue_b_while_a_runs(void)
{
    TEST_ASSERT_TRUE(send(NRF_PRESET_START, A));
    tick();
    replies(A, OK, -1, 0);
    TEST_ASSERT_TRUE(owned);
    TEST_ASSERT_TRUE(send(NRF_PRESET_START, B));
}
static void check_stop(uint8_t target)
{
    TEST_ASSERT_TRUE(send(NRF_PRESET_STOP, target));
    TEST_ASSERT_EQUAL_INT(target == B, owned);
    TEST_ASSERT_EQUAL_UINT(target == B ? 0 : 1, brakes);
    TEST_ASSERT_EQUAL_UINT(B, watermark);
    tick();
    tick();
    replies(B, INVALID, target, OK);
    TEST_ASSERT_EQUAL_UINT(target == B ? A : 0, running);
    TEST_ASSERT_EQUAL_UINT(1, starts);
}
static void test_stop_active_while_b_queued(void) { queue_b_while_a_runs(); check_stop(A); }
static void test_stop_queued_b_leaves_a_running(void) { queue_b_while_a_runs(); check_stop(B); }
static void test_wildcard_stops_a_and_cancels_b(void) { queue_b_while_a_runs(); check_stop(0); }
static void test_wrong_stop_keeps_b(void)
{
    queue_b_while_a_runs();
    TEST_ASSERT_TRUE(send(NRF_PRESET_STOP, C));
    replies(-1, 0, C, WRONG);
    TEST_ASSERT_TRUE(owned);
    tick();
    replies(B, BUSY, -1, 0);
    TEST_ASSERT_EQUAL_UINT(0, watermark);
}
static void test_unread_b_failure_preserved(void)
{
    queue_b_while_a_runs();
    tick(); /* B 此时已有 BUSY 回执，A 仍有驱动。 */
    TEST_ASSERT_TRUE(send(NRF_PRESET_STOP, A));
    TEST_ASSERT_FALSE(owned);
    tick();
    replies(B, BUSY, A, OK);
    TEST_ASSERT_EQUAL_UINT(0, watermark);
}
static void interrupt_b_claim(void)
{
    command_hook = NULL;
    TEST_ASSERT_TRUE(send(NRF_PRESET_STOP, B));
    TEST_ASSERT_EQUAL_UINT(B, watermark);
}
static void test_stop_preempts_b_already_taken(void)
{
    command_hook = interrupt_b_claim;
    TEST_ASSERT_TRUE(send(NRF_PRESET_START, B));
    tick();
    tick();
    replies(B, INVALID, B, OK);
    TEST_ASSERT_EQUAL_UINT(0, starts);
}
static void stop_during_archive(void)
{
    TEST_ASSERT_TRUE(send(NRF_PRESET_STOP, 0));
    TEST_ASSERT_EQUAL_UINT(1, brakes);
    now += 30000u; /* 慢擦除后 STOP 仍应被领取。 */
}
static void test_stop_during_maintenance(void)
{
    archive_hook = stop_during_archive;
    maintain();
    replies(-1, 0, 0, OK);
}
/** @brief KEY0 启动并取得本地轮号后，定向 STOP 同样可越过排队的无线 B。 */
static void test_stop_locally_started_a(void)
{
    route_test_key_start();
    tick();
    TEST_ASSERT_EQUAL_UINT(A, running);
    TEST_ASSERT_TRUE(send(NRF_PRESET_START, B));
    check_stop(A);
}
/** @brief KEY1 在入队后取消 B；按住时拒绝 C，松开后旧事务均已终结。 */
static void test_key_stop_and_held_start_receipts(void)
{
    TEST_ASSERT_TRUE(send(NRF_PRESET_START, B));
    route_test_key_stop(true);
    TEST_ASSERT_EQUAL_UINT(B, watermark);
    replies(B, INVALID, -1, 0);
    TEST_ASSERT_TRUE(send(NRF_PRESET_START, C));
    TEST_ASSERT_EQUAL_UINT(C, watermark);
    route_test_key_start();
    route_test_key_stop(false);
    tick();
    tick();
    replies(C, INVALID, -1, 0);
    TEST_ASSERT_EQUAL_UINT(0, starts);
}
/** @brief 让 C 的错轮 STOP 回执占槽，然后在取回前停车，检查撤驱动和取消凭据。 */
static void stop_with_previous_reply(uint8_t target)
{
    queue_b_while_a_runs();
    TEST_ASSERT_TRUE(send(NRF_PRESET_STOP, C));
    TEST_ASSERT_FALSE(send(NRF_PRESET_STOP, target)); // 无第二个无线 STOP 回执槽。
    TEST_ASSERT_EQUAL_INT(target == B, owned);
    TEST_ASSERT_EQUAL_UINT(B, watermark); // 即使此刻复位，B 也已取消。
    tick();
    replies(B, INVALID, C, WRONG);
    TEST_ASSERT_EQUAL_UINT(target == B ? A : 0, running);
    if (target == B)
    {
        TEST_ASSERT_TRUE(send(NRF_PRESET_START, C));
        TEST_ASSERT_TRUE(send(NRF_PRESET_STOP, B)); // 重试 B 的 STOP，不取消 C 也不撤 A。
        replies(-1, 0, B, OK);
        tick();
        replies(C, BUSY, -1, 0);
        TEST_ASSERT_TRUE(owned);
        TEST_ASSERT_EQUAL_UINT(B, watermark);
    }
}
static void test_full_stop_slot_still_stops_a(void) { stop_with_previous_reply(A); }
static void test_full_stop_slot_still_cancels_b(void) { stop_with_previous_reply(B); }
/** @brief 本地轮号刚分配，驱动已领取，模拟无线任务在 worker 发布遥测前抢占。 */
static void stop_before_local_status(void)
{
    TEST_ASSERT_TRUE(send(NRF_PRESET_START, B));
    TEST_ASSERT_TRUE(send(NRF_PRESET_STOP, A));
    TEST_ASSERT_FALSE(owned);
    TEST_ASSERT_EQUAL_UINT(B, watermark);
}
static void test_target_stop_inside_local_claim(void)
{
    claimed_hook = stop_before_local_status;
    route_test_key_start();
    tick();
    tick();
    replies(B, INVALID, A, OK);
    TEST_ASSERT_EQUAL_UINT(0, running);
}
/** @brief 本地轮号尚未分配时定向 STOP 到达，首次知道目标时应在下一次任务调度前撤驱动。 */
static void stop_before_local_assignment(void)
{
    TEST_ASSERT_TRUE(send(NRF_PRESET_START, B));
    TEST_ASSERT_TRUE(send(NRF_PRESET_STOP, A));
}
static void test_stop_before_local_id_is_known(void)
{
    command_hook = stop_before_local_assignment;
    route_test_key_start();
    tick();
    TEST_ASSERT_FALSE(owned);
    TEST_ASSERT_EQUAL_UINT(B, watermark);
    tick();
    replies(B, INVALID, A, OK);
}
int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_queued_maintenance);
    RUN_TEST(test_executing_maintenance);
    RUN_TEST(test_maintenance_after_both_starts);
    RUN_TEST(test_read_yields_to_wireless);
    RUN_TEST(test_read_yields_to_key);
    RUN_TEST(test_start_during_read);
    RUN_TEST(test_late_start_during_read);
    RUN_TEST(test_start_ttl_and_tick_wrap);
    RUN_TEST(test_stop_active_while_b_queued);
    RUN_TEST(test_stop_queued_b_leaves_a_running);
    RUN_TEST(test_wildcard_stops_a_and_cancels_b);
    RUN_TEST(test_wrong_stop_keeps_b);
    RUN_TEST(test_unread_b_failure_preserved);
    RUN_TEST(test_stop_preempts_b_already_taken);
    RUN_TEST(test_stop_during_maintenance);
    RUN_TEST(test_stop_locally_started_a);
    RUN_TEST(test_key_stop_and_held_start_receipts);
    RUN_TEST(test_full_stop_slot_still_stops_a);
    RUN_TEST(test_full_stop_slot_still_cancels_b);
    RUN_TEST(test_target_stop_inside_local_claim);
    RUN_TEST(test_stop_before_local_id_is_known);
    return UNITY_END();
}
