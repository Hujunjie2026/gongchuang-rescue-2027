/** @file test_route_runner.c @brief 用车载时钟复现 T7 全部 47 秒，故障注入位置为无线请求边界及传感器。 */
#include "unity.h"
#include "route_runner.h"
#include "route_control.h"
#include "run_store.h"
#include "sample_log.h"
#include "motor.h"
#include <string.h>

static run_store_info_t store;
static bool owned, no_card, create_fails;
static motor_route_end_t release_result;
static uint8_t probe_state;
static bool stop_after_owned_read, stop_at_final_record, stopped_while_owned;
static uint32_t watermark;
static unsigned claims, changes, records;
static uint8_t first[64], last[64];
static uint32_t hash;
static uint8_t req[22], reply[22];
static const int16_t turns[] = {0,6500,-3500,7500,0,7500};
static const uint16_t times[] = {3500,4000,3500,4500,3500,4500};

/** @brief 模拟单槽写入的状态边界；Flash 掉电恢复另由 test_run_store 覆盖。 */
bool run_store_init(void) { return true; }
uint8_t sample_log_media_state(void) { return no_card ? SAMPLE_MEDIA_ABSENT : probe_state; }
bool run_store_refresh(void) { return !no_card; }
uint32_t run_store_watermark(void) { return watermark > store.id ? watermark : store.id; }
void run_store_note_id(uint32_t id) { watermark = id; }
run_store_info_t run_store_info(void) { return store; }
bool sample_log_begin(uint32_t id)
{
    if (no_card) return true;
    if (create_fails) return false;
    if (store.state == RUN_STORE_WRITING || id <= store.id) return false;
    store = (run_store_info_t){.id=id,.state=RUN_STORE_WRITING};
    return true;
}
bool sample_log_route(const uint8_t b[64])
{
    const unsigned n = 64;
    if (stop_at_final_record && (b[5] & 8u))
    {
        stopped_while_owned |= owned;
        owned = false;
    }
    if (no_card) return true; // 无卡照常运动，保留旧槽和记录数。
    if (!records++) memcpy(first,b,n);
    memcpy(last,b,n);
    store.size += n;
    return true;
}
void sample_log_stop(void) { store.flags |= RUN_END_STOP; }
bool sample_log_finish(bool partial)
{
    if (no_card) return true;
    store.partial = partial;
    if (partial) store.flags |= RUN_END_EARLY;
    store.state = RUN_STORE_READY;
    return true;
}
bool run_store_read(uint32_t id, uint64_t offset, uint8_t *out, uint8_t n)
{
    if (id != store.id || offset+n > sizeof first) return false;
    memcpy(out,first+offset,n);
    return true;
}
bool run_store_delete(uint32_t id,uint64_t size,uint32_t crc)
{
    if (id!=store.id || size!=store.size || crc!=store.crc) return false;
    store=(run_store_info_t){.id=id};
    return true;
}

/** @brief 模拟路线独占及双轮限幅，TIM6 物理截止由 test_motor_test_wheels 独立测试。 */
bool motor_route_owned(void)
{
    bool snapshot = owned;
    if (stop_after_owned_read)
    {
        // 注入 KEY1：任务已取得末拍快照，但还没执行释放；恢复后使用旧快照。
        stopped_while_owned |= owned;
        owned = false;
        stop_after_owned_read = false;
    }
    return snapshot;
}
uint32_t motor_stop_generation(void) { return 0; }
void params_wait_store_idle(void) { }
bool motor_route_claim(uint32_t generation)
{
    if (generation != motor_stop_generation()) return false;
    ++claims;
    release_result = MOTOR_ROUTE_LOST;
    return owned=true;
}
bool motor_route_begin_segment(uint16_t ms) { ++changes; return owned && ms; }
bool motor_route_apply(int16_t l,int16_t r,uint16_t ms)
{
    TEST_ASSERT_INT_WITHIN(800,0,l);
    TEST_ASSERT_INT_WITHIN(800,0,r);
    return owned && ms>0;
}
motor_route_end_t motor_route_release(void)
{
    if (owned) release_result = MOTOR_ROUTE_RELEASED;
    else if (stopped_while_owned) release_result = MOTOR_ROUTE_STOPPED;
    owned = false;
    return release_result;
}

/** @brief 以下辅助函数模拟真实小端协议，不直接操作被测执行器的内部状态。 */
static void word(uint8_t *p,uint32_t v,unsigned n)
{
    for (unsigned i=0;i<n;i++) p[i]=(uint8_t)(v>>(8*i));
}
static void request(unsigned op,uint32_t id,uint32_t arg)
{
    memset(req,0,sizeof req);
    req[0]=(uint8_t)op;
    word(req+2,id,4);
    word(req+6,arg,4);
}
static uint8_t send(void)
{
    route_runner_command(req,reply,0);
    return reply[6];
}
static void load_steps(void)
{
    hash=UINT32_MAX;
    for (unsigned i=0;i<12;i++)
    {
        request(2,123,i);
        word(req+10,800,2);
        word(req+12,800,2);
        word(req+14,times[i%6],2);
        word(req+16,(uint16_t)turns[i%6],2);
        TEST_ASSERT_EQUAL(0,send());
        TEST_ASSERT_EQUAL(0,send()); // 丢 STEP 回复重试。
        for(unsigned j=10;j<18;j++)
        {
            hash ^= req[j];
            for(unsigned bit=0;bit<8;bit++) hash=(hash>>1)^((0u-(hash&1u))&0xedb88320u);
        }
    }
    request(3,123,12);
    word(req+10,~hash,4);
}

/** @brief 两次提交同一启动请求，覆盖首个确认丢失。 */
static void plan(void)
{
    load_steps();
    TEST_ASSERT_EQUAL(0,send());
    TEST_ASSERT_EQUAL(0,send()); // 丢 START 回复，同一轮只执行一次。
}

void setUp(void)
{
    stop_after_owned_read = stop_at_final_record = stopped_while_owned = false;
    no_card = create_fails = false;
    probe_state = SAMPLE_MEDIA_READY;
    watermark = 0;
    store=(run_store_info_t){0};
    claims=changes=records=0;
    owned=false;
    route_runner_init();
}
void tearDown(void) {}

/** @brief 开始后 47 秒完全不收无线帧；输入独立生成的期望航向，跨过 ±180° 及毫秒回绕。 */
static void offline_route(void)
{
    plan();
    uint32_t t0=UINT32_MAX-2500;
    route_feedback_t f={.hwt_valid=true,.imu_valid=true,.selftest_passed=true,.yaw_cdeg=1000};
    route_runner_tick(t0-110,true,&f);
    route_runner_tick(t0-100,true,&f);
    route_runner_tick(t0-50,true,&f);
    unsigned t=0;
    int32_t heading=1000;
    for (unsigned i=0;i<12;i++)
    {
        for(unsigned phase=0;phase<times[i%6];phase+=10,t+=10)
        {
            int32_t yaw=heading+turns[i%6]*(int32_t)phase/times[i%6];
            f.yaw_cdeg=(int16_t)((yaw+18000)%36000-18000);
            route_runner_tick(t0+t,true,&f);
            if (t == 0)
            {
                route_status_t running = route_runner_status();
                TEST_ASSERT_EQUAL(3, running.phase);
                TEST_ASSERT_EQUAL(1, running.flags);
                TEST_ASSERT_EQUAL_UINT32(123, running.run_id);
                TEST_ASSERT_EQUAL_UINT32(0, running.archive_id);
            }
        }
        heading+=turns[i%6];
    }
    f.yaw_cdeg=1000;
    route_runner_tick(t0+t,true,&f);
    TEST_ASSERT_EQUAL(4, route_runner_status().phase);
    TEST_ASSERT_EQUAL(1, route_runner_status().reason);
    TEST_ASSERT_EQUAL(1, route_runner_status().flags);
    TEST_ASSERT_EQUAL(47000,t);
    TEST_ASSERT_EQUAL(1,claims);
    TEST_ASSERT_EQUAL(12,changes);
    TEST_ASSERT_EQUAL(941,records);
    TEST_ASSERT_EQUAL(11,last[4]);
    TEST_ASSERT_BITS_HIGH(8,last[5]);
    TEST_ASSERT_FALSE(owned);
    TEST_ASSERT_FALSE(store.partial);
    TEST_ASSERT_EQUAL(RUN_STORE_READY,store.state);
    request(2,124,0);
    TEST_ASSERT_EQUAL(2,send()); // 空步骤时长为零，仍应按参数错误拒绝。
    request(4,123,0);
    TEST_ASSERT_EQUAL(0,send());
    TEST_ASSERT_EQUAL_MEMORY(first,reply+11,11);
    request(5,123,1);
    TEST_ASSERT_EQUAL(2,send());
    request(5,124,store.size);
    TEST_ASSERT_EQUAL(3,send());
    request(5,123,store.size);
    TEST_ASSERT_EQUAL(0,send());
    TEST_ASSERT_EQUAL(RUN_STORE_EMPTY,store.state);
    request(2,123,0);
    TEST_ASSERT_EQUAL(3,send());
}

/** @brief 有效无线独立性不得绕过比赛锁、航向失效或本地电机租期。 */
static void interrupted(unsigned reason)
{
    route_feedback_t f={.hwt_valid=true,.imu_valid=true,.selftest_passed=true};
    plan();
    route_runner_tick(10,true,&f);
    route_runner_tick(20,true,&f);
    route_runner_tick(70,true,&f);
    route_runner_tick(120,true,&f);
    if (reason==1) f.hwt_valid=false;
    if (reason==2) owned=false;
    route_runner_tick(130,reason!=0,&f);
    TEST_ASSERT_TRUE(store.partial);
    TEST_ASSERT_FALSE(owned);
    TEST_ASSERT_EQUAL(RUN_STORE_READY,store.state);
}
static void match_lock_stops(void){interrupted(0);}
static void stale_heading_stops(void){interrupted(1);}
static void lost_lease_stops(void){interrupted(2);}

/** @brief 通过实际路线调度与 64 字节日志核对阻尼使用 BMI，保留的 HWT 读数仍是原始值。 */
static void gated_motion_feedback(void)
{
    route_feedback_t f = {.hwt_valid=true, .imu_valid=true, .selftest_passed=true,
                          .rate_pair_fresh=true, .acc_mg={0,0,-1000}};
    plan();
    for (uint32_t t = 0; t <= 110; t += 10)
    {
        f.hwt_ms = t;
        route_runner_tick(t, true, &f);
    }
    // 首段无角差，HWT 10°/s、BMI 14°/s。配平 −15‰，合格时阻尼 −12‰，否则 −10‰。
    f.wz_mdps = 10000;
    f.gyro_mdps[2] = 14000;
    for (unsigned i = 0; i < 7; ++i)
    {
        f.hwt_ms = 160 + 50*i;
        f.imu_valid = i != 1;
        f.rate_pair_fresh = i != 2;
        f.acc_mg[2] = i == 3 ? -1800 : (i == 5 ? 1000 : -1000);
        f.gyro_mdps[2] = i == 4 ? INT32_MIN : 14000;
        route_runner_tick(f.hwt_ms, true, &f);
        TEST_ASSERT_TRUE(owned);
        TEST_ASSERT_EQUAL_INT(i == 0 || i == 6 ? 773 : 775, last[60] | last[61] << 8);
        TEST_ASSERT_EQUAL_INT(800, last[62] | last[63] << 8);
        TEST_ASSERT_EQUAL_INT(10000, last[24] | last[25] << 8);
    }
    // 直行时出现单侧计数尖峰，当拍撤驱动，封存触发帧。
    f.enc[0] = INT32_MIN;
    f.hwt_ms += 10;
    route_runner_tick(f.hwt_ms, true, &f);
    TEST_ASSERT_FALSE(owned);
    TEST_ASSERT_TRUE(store.partial);
    TEST_ASSERT_EQUAL_INT(0, last[60] | last[61] | last[62] | last[63]);
}

/** @brief 通用停车撤销已受理但尚在写开轮记录的路线，准备流程不得重新领取电机。 */
static void stop_while_preparing(void)
{
    route_feedback_t f={.hwt_valid=true,.imu_valid=true,.selftest_passed=true};
    plan();
    owned=false;
    route_runner_tick(10,true,&f);
    route_runner_tick(20,true,&f);
    TEST_ASSERT_EQUAL(1,claims);
    TEST_ASSERT_EQUAL(0,changes);
    TEST_ASSERT_TRUE(store.partial);
}

/** @brief 编码器在静止窗口内变化，整轮不施加驱动；读数保留单调总计。 */
static void rolling_start_rejected(void)
{
    route_feedback_t f={.hwt_valid=true,.imu_valid=true,.selftest_passed=true};
    plan();
    route_runner_tick(0,true,&f);
    route_runner_tick(10,true,&f);
    ++f.enc[1];
    route_runner_tick(20,true,&f);
    TEST_ASSERT_FALSE(owned);
    TEST_ASSERT_EQUAL(0,changes);
    TEST_ASSERT_TRUE(store.partial);
}

/** @brief 请求已经入队时另一个入口先执行全局停车，旧 START 随后处理不能给驱动。 */
static void stop_before_dispatch(void)
{
    load_steps();
    route_runner_command(req,reply,UINT32_MAX);
    TEST_ASSERT_EQUAL(2,reply[6]);
    TEST_ASSERT_FALSE(owned);
    TEST_ASSERT_FALSE(route_runner_active());
}

/** @brief 实际操作码重传、预检失败与封存；已受理的轮次不能重复领取电机。 */
static void preset_status_after_preflight(void)
{
    request(8, 700, 0);
    TEST_ASSERT_EQUAL(0, send());
    TEST_ASSERT_EQUAL(0, send());
    TEST_ASSERT_EQUAL(1, claims);
    route_status_t s = route_runner_status();
    TEST_ASSERT_EQUAL(2, s.phase);
    TEST_ASSERT_EQUAL_UINT32(700, s.run_id);
    TEST_ASSERT_EQUAL(0, s.flags);
    route_feedback_t f = {.selftest_passed = true, .imu_valid = true};
    route_runner_tick(0, true, &f);
    route_runner_tick(10, true, &f); // 航向未通过预检。
    s = route_runner_status();
    TEST_ASSERT_EQUAL(4, s.phase);
    TEST_ASSERT_EQUAL(4, s.reason);
    TEST_ASSERT_EQUAL(2, s.flags);
    TEST_ASSERT_EQUAL_UINT32(700, s.archive_id);
    req[1]++;
    TEST_ASSERT_EQUAL(0, send());
    request(8, 701, 0);
    TEST_ASSERT_EQUAL(0, send()); // 历史 READY 不再占用下一轮的记录槽。
    TEST_ASSERT_EQUAL(2, claims);
    TEST_ASSERT_EQUAL_UINT32(700, route_runner_status().archive_id);
}

/** @brief 立即停车、换 tag 重发 START/STOP 都不产生第二段运动。 */
static void preset_stop_before_first_tick(void)
{
    request(8, 710, 0);
    TEST_ASSERT_EQUAL(0, send());
    request(9, 711, 0);
    TEST_ASSERT_EQUAL(3, send());
    TEST_ASSERT_TRUE(owned);
    request(9, 0, 0);
    TEST_ASSERT_EQUAL(0, send());
    TEST_ASSERT_EQUAL(0, send());
    request(8, 710, 0);
    TEST_ASSERT_EQUAL(0, send());
    TEST_ASSERT_FALSE(owned);
    TEST_ASSERT_EQUAL(1, claims);
    route_status_t s = route_runner_status();
    TEST_ASSERT_EQUAL(4, s.phase);
    TEST_ASSERT_EQUAL(2, s.reason);
    TEST_ASSERT_EQUAL_UINT32(710, s.run_id);
    TEST_ASSERT_EQUAL_UINT32(0, s.archive_id);
}

/** @brief 旧 NOR 待取且无 TF 时两轮都可启动，旧档可见、轮号单调。 */
static void no_card_two_rounds_with_legacy_ready(void)
{
    no_card = true;
    store = (run_store_info_t){.state=RUN_STORE_READY,.id=4,.size=64,.medium=RUN_MEDIA_NOR};
    route_runner_init();
    for (unsigned i=0; i<2; ++i)
    {
        request(8, 900+i, 0);
        TEST_ASSERT_EQUAL(0, send());
        route_feedback_t f={.hwt_valid=true, .imu_valid=true, .selftest_passed=true};
        for (unsigned t=0; t<=110; t+=10)
        {
            f.hwt_ms = t;
            route_runner_tick(t,true,&f);
        }
        TEST_ASSERT_EQUAL(3, route_runner_status().phase);
        TEST_ASSERT_BITS_HIGH(1, route_runner_status().flags);
        TEST_ASSERT_EQUAL(0, records);
        TEST_ASSERT_EQUAL_UINT32(4, route_runner_status().archive_id);
        request(9, 900+i, 0);
        TEST_ASSERT_EQUAL(0, send());
        route_runner_tick(120,true,&f);
        TEST_ASSERT_FALSE(route_runner_active());
        TEST_ASSERT_EQUAL(4, route_runner_status().phase);
        TEST_ASSERT_EQUAL(2, route_runner_status().reason);
        TEST_ASSERT_EQUAL_UINT32(4, store.id);
        TEST_ASSERT_EQUAL_UINT32(64, store.size);
    }
}

/** @brief 有卡禁写/坏卷立即拒绝，开档 I/O 错误在预检撤驱动；修复后可重新启动。 */
static void card_fault_gates_first_output(void)
{
    probe_state = SAMPLE_MEDIA_READ_ONLY;
    request(8, 910, 0);
    TEST_ASSERT_EQUAL(4,send());
    TEST_ASSERT_FALSE(owned);
    probe_state = SAMPLE_MEDIA_IO;
    TEST_ASSERT_EQUAL(4,send());
    probe_state = SAMPLE_MEDIA_READY;
    create_fails = true;
    TEST_ASSERT_EQUAL(0,send());
    route_feedback_t feedback = {.selftest_passed=true,.hwt_valid=true,.imu_valid=true};
    route_runner_tick(0,true,&feedback);
    TEST_ASSERT_FALSE(owned);
    TEST_ASSERT_EQUAL(0,changes);
    TEST_ASSERT_EQUAL(11,route_runner_status().reason);
    create_fails = false;
    request(8,911,0);
    TEST_ASSERT_EQUAL(0,send());
    TEST_ASSERT_TRUE(route_runner_active());
}

/** @brief 启动单段 20 ms 滑行路线并推进到末拍前。CRC 由 zlib 对 8 字节计划独立计算。 */
static void final_tick_interleaving(bool key_first)
{
    route_feedback_t f = {.selftest_passed=true, .imu_valid=true, .hwt_valid=true};
    request(2, 44, 0);
    word(req+14,20,2);
    TEST_ASSERT_EQUAL(0,send());
    request(3,44,1);
    word(req+10,0xba591fa1u,4);
    TEST_ASSERT_EQUAL(0,send());
    route_runner_tick(0,true,&f);
    route_runner_tick(10,true,&f);
    route_runner_tick(60,true,&f);
    route_runner_tick(110,true,&f);
    TEST_ASSERT_TRUE(owned);

    // 两次注入分别落在末次快照之后和最终快照开始写入之时。
    stop_after_owned_read = key_first;
    stop_at_final_record = !key_first;
    route_runner_tick(130,true,&f);
    // 队列里滞后的 STOP 交给路线任务后也不能改写已经封存的结果。
    request(9,44,0);
    TEST_ASSERT_EQUAL(0,send());
    route_status_t status = route_runner_status();
    TEST_ASSERT_FALSE(owned);
    TEST_ASSERT_EQUAL(4,status.phase);
    TEST_ASSERT_EQUAL(key_first ? 2 : 1,status.reason);
    TEST_ASSERT_EQUAL(key_first,store.partial);
    TEST_ASSERT_EQUAL_UINT8(key_first ? RUN_END_EARLY | RUN_END_STOP : 0,status.archive_flags);
    TEST_ASSERT_EQUAL(2,records);
    TEST_ASSERT_BITS_HIGH(8,last[5]);
}
/** @brief KEY1 在末次持有检查及自然完成之间先取得撤驱动权。 */
static void key1_before_final_release(void) { final_tick_interleaving(true); }
/** @brief 自然结束已经释放驱动，KEY1 在写尾帧时才到。 */
static void key1_after_final_release(void) { final_tick_interleaving(false); }

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(preset_status_after_preflight);
    RUN_TEST(preset_stop_before_first_tick);
    RUN_TEST(offline_route);
    RUN_TEST(match_lock_stops);
    RUN_TEST(stale_heading_stops);
    RUN_TEST(lost_lease_stops);
    RUN_TEST(gated_motion_feedback);
    RUN_TEST(stop_while_preparing);
    RUN_TEST(rolling_start_rejected);
    RUN_TEST(stop_before_dispatch);
    RUN_TEST(no_card_two_rounds_with_legacy_ready);
    RUN_TEST(card_fault_gates_first_output);
    RUN_TEST(key1_before_final_release);
    RUN_TEST(key1_after_final_release);
    return UNITY_END();
}
