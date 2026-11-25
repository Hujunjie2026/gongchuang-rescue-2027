/** @file radio_host.c @brief 驱动真实无线事务和执行邮箱，测试控制何时领取请求和回执。 */
#include "stm32f4xx.h"
#include "../../app/route_test.c"

host_rcc_t host_rcc;
host_pwr_t host_pwr;
host_rtc_t host_rtc;
static nrf_route_exchange_t exchange;

/** @brief 投递一条 22 B 请求；返回 1 表示立即产生回执，0 表示执行任务稍后回复。 */
int host_receive(const uint8_t req[22], uint8_t reply[22])
{
    return nrf_route_receive(&exchange, req, route_test_request, reply);
}
/** @brief 在可控调度点运行一次真实邮箱处理。不推进路线控制时钟。 */
void host_service(void) { service_controls(); }
/** @brief 从真实邮箱取得最多一个回执，并验证无线事务关联。 */
int host_reply(uint8_t reply[22])
{
    return route_test_reply(reply) && nrf_route_complete(&exchange, reply);
}
/** @brief 读取真实路线生命周期；3 表示运行。 */
int host_phase(void) { return route_runner_status().phase; }

/* 调度与传感器替身。路线反馈由 route_host_feedback 注入。 */
void host_defer_switch(void) {}
int host_resume_switch(void) { return 0; }
uint32_t osKernelGetTickCount(void) { return 0; }
osThreadId_t osThreadNew(osThreadFunc_t f, void *arg, const osThreadAttr_t *attr)
{ (void)f; (void)arg; (void)attr; return NULL; }
osStatus_t osDelayUntil(uint32_t t) { (void)t; abort(); }
osStatus_t osDelay(uint32_t t) { (void)t; abort(); }
void run_archive_service(archive_request_t *request) { (void)request; abort(); }
selftest_result_t selftest_last_result(void) { return SELFTEST_PASS; }
void encoder_get_totals(int32_t counts[MOTOR_COUNT]) { memset(counts, 0, sizeof(int32_t) * MOTOR_COUNT); }
bool hwt101_latest(uint32_t *ms, int16_t *yaw, int32_t *rate)
{ (void)ms; (void)yaw; (void)rate; return false; }
bool imu_get(imu_sample_t *out) { (void)out; return false; }
uint32_t time_us(void) { return 0; }

/** @brief 主机备份域只模拟四个水位寄存器，无外部晶振等待。 */
void archive_clock_prepare(void) {}
