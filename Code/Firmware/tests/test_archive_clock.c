/** @file test_archive_clock.c @brief 用真实 TIM2 扩展及串口解析验证校时；RTC 寄存器边界见 RM0090 §23。 */
#include "unity.h"
#include "../app/archive_clock.c" /* 模拟复位时只清本模块 BSS，备份域可独立保留或掉电。 */
#include <stdarg.h>
#include <stdio.h>

uint32_t clock_host_primask;
static bool require_irq_mask;
clock_host_rcc_t clock_rcc;
clock_host_pwr_t clock_pwr;
clock_host_rtc_t clock_rtc;
static uint32_t counter, increment, ticks, ready_at, competing_at, depth;
static char line[160];
static const uint64_t leap_end = UINT64_C(1709251199123456); /* 2024-02-29 23:59:59.123456Z */

void host_defer_switch(void) { ++depth; }
int host_resume_switch(void) { TEST_ASSERT_TRUE(depth > 0); --depth; return 0; }
uint32_t clock_host_counter(void)
{
    if (require_irq_mask)
        TEST_ASSERT_EQUAL_UINT32(1u, clock_host_primask);
    uint32_t value = counter;
    counter += increment;
    return value;
}
uint32_t osKernelGetTickCount(void) { return ticks; }
osStatus_t osDelay(uint32_t ms)
{
    TEST_ASSERT_EQUAL_UINT(0, depth); /* 等待晶振时高优先级任务仍可抢占。 */
    ticks += ms;
    if (ticks == ready_at) RCC->BDCR |= RCC_BDCR_LSERDY;
    if (ticks == competing_at) RCC->BDCR |= RCC_BDCR_RTCEN | (2u << 8);
    return osOK;
}
int log_printf(const char *fmt, ...)
{
    va_list args;
    va_start(args,fmt);
    int n = vsnprintf(line, sizeof line, fmt, args);
    va_end(args);
    return n;
}
void setUp(void)
{
    clock_host_primask = 0;
    require_irq_mask = false;
    clock_rcc = (clock_host_rcc_t){0};
    clock_pwr = (clock_host_pwr_t){0};
    clock_rtc = (clock_host_rtc_t){0};
    anchor = (archive_clock_snapshot_t){0};
    counter = ticks = increment = depth = 0;
    ready_at = competing_at = UINT32_MAX;
    line[0] = 0;
}
void tearDown(void) { TEST_ASSERT_EQUAL_UINT(0, depth); }

/** @brief 以真实登记格式解析 CLOCK、错误报文和十进制诊断输入，输出使用 newlib 可用的格式。 */
static cli_result_t dispatch(const char *s)
{
    const cli_cmd_t cmds[] = {{"archive",2,7,archive_clock_cmd,""},{"time",1,2,archive_clock_cmd,""},
                              {"clock",1,2,archive_clock_cmd,""}};
    char buf[100];
    snprintf(buf,sizeof buf,"%s",s);
    return cli_dispatch(cmds,3,buf);
}
static void test_wire_and_epoch(void)
{
    TEST_ASSERT_FALSE(archive_clock_snapshot().utc_valid);
    TEST_ASSERT_EQUAL_INT(CLI_OK, dispatch("archive CLOCK a000000C 0006128E 0E8E4000"));
    TEST_ASSERT_EQUAL_STRING("ARC a000000C CLOCK 0006128E 0E8E4000\r\n", line);
    TEST_ASSERT_EQUAL_UINT64(leap_end, archive_clock_snapshot().utc_us);
    TEST_ASSERT_EQUAL_INT(CLI_ERR_HANDLER, dispatch("archive CLOCK 00000001 0006128x 00000000"));
    TEST_ASSERT_EQUAL_STRING("ARC 00000001 ERR ARG\r\n", line);
    TEST_ASSERT_EQUAL_INT(CLI_ERR_HANDLER, dispatch("time set 18446744073709551616"));
    TEST_ASSERT_EQUAL_UINT64(leap_end, archive_clock_snapshot().utc_us);
    TEST_ASSERT_EQUAL_INT(CLI_OK, dispatch("clock set 18446744073709551615"));
    TEST_ASSERT_NOT_NULL(strstr(line," utc_us=18446744073709551615\r\n"));
    TEST_ASSERT_EQUAL_INT(CLI_OK, dispatch("time set 0"));
    TEST_ASSERT_TRUE(archive_clock_snapshot().utc_valid);
    TEST_ASSERT_EQUAL_UINT64(0, archive_clock_snapshot().utc_us);
}
static void test_start_before_sync_wrap_and_resync(void)
{
    counter = UINT32_MAX - 10u;
    archive_clock_snapshot_t start = archive_clock_snapshot();
    counter += 21u;
    archive_clock_set_utc_us(leap_end);
    counter += 70u;
    archive_clock_snapshot_t end = archive_clock_snapshot();
    uint64_t utc;
    TEST_ASSERT_FALSE(start.utc_valid);
    TEST_ASSERT_EQUAL_UINT64(91u, end.mono_us - start.mono_us);
    TEST_ASSERT_EQUAL_UINT64(leap_end + 70u, end.utc_us);
    TEST_ASSERT_TRUE(archive_clock_to_utc(&end, start.mono_us, &utc));
    TEST_ASSERT_EQUAL_UINT64(leap_end - 21u, utc);
    archive_clock_set_utc_us(100);
    TEST_ASSERT_EQUAL_UINT64(100, archive_clock_snapshot().utc_us);
    TEST_ASSERT_TRUE(archive_clock_to_utc(&end,start.mono_us,&utc)); /* 旧轮保留原有校时关系。 */
    TEST_ASSERT_EQUAL_UINT64(leap_end - 21u,utc);
}
/** @brief 嵌套关中断读取 TIM2，跨回绕仍递增，并逐次恢复调用者的 PRIMASK。 */
static void test_isr_monotonic_mask(void)
{
    require_irq_mask = true;
    counter = UINT32_MAX - 1u;
    clock_host_primask = 1u;
    uint64_t before = time_us64();
    TEST_ASSERT_EQUAL_UINT32(1, clock_host_primask);
    counter = 2;
    clock_host_primask = 0u;
    TEST_ASSERT_EQUAL_UINT64(before + 4u, time_us64());
    TEST_ASSERT_EQUAL_UINT32(0, clock_host_primask);
}
static void test_conversion_boundaries(void)
{
    archive_clock_snapshot_t p = {.mono_us=5,.utc_us=1,.utc_valid=true};
    uint64_t v = 123;
    TEST_ASSERT_FALSE(archive_clock_to_utc(&p,1,&v));
    TEST_ASSERT_EQUAL_UINT64(123,v);
    p.utc_us = UINT64_MAX;
    TEST_ASSERT_FALSE(archive_clock_to_utc(&p,6,&v));
    TEST_ASSERT_EQUAL_UINT64(123,v);
    p.utc_valid = false;
    TEST_ASSERT_FALSE(archive_clock_to_utc(&p,5,&v));
}
static void test_fresh_domain_and_timeout(void)
{
    ready_at = 4;
    archive_clock_prepare();
    TEST_ASSERT_TRUE(lse_calendar());
    TEST_ASSERT_EQUAL_UINT(4,ticks);
    TEST_ASSERT_EQUAL_UINT(0,PWR->CR);
    RCC->BDCR = 0;
    ready_at = UINT32_MAX;
    archive_clock_prepare();
    TEST_ASSERT_EQUAL_UINT(0,RCC->BDCR & RCC_BDCR_RTCSEL);
    TEST_ASSERT_EQUAL_UINT(1504,ticks);
}
static void test_legacy_lsi_and_early_stop(void)
{
    competing_at = 2;
    ready_at = 4;
    archive_clock_prepare();
    TEST_ASSERT_EQUAL_UINT(2u << 8,RCC->BDCR & RCC_BDCR_RTCSEL);
    uint32_t old = RCC->BDCR;
    archive_clock_prepare();
    archive_clock_set_utc_us(leap_end);
    TEST_ASSERT_EQUAL_UINT(old,RCC->BDCR);
    TEST_ASSERT_EQUAL_UINT(0,RTC->BKP0R);
    TEST_ASSERT_EQUAL_INT(CLI_OK, dispatch("time source"));
    TEST_ASSERT_EQUAL_STRING("RTC source=LSI calibrated=0\r\n", line);
    TEST_ASSERT_TRUE(archive_clock_snapshot().utc_valid);
    anchor = (archive_clock_snapshot_t){0};
    TEST_ASSERT_FALSE(archive_clock_snapshot().utc_valid);
}
/** @brief PC 在路线任务选源前校时；同一笔设置应等到晶振可用并提交到日历。 */
static void test_sync_before_rtc_selected(void)
{
    ready_at = 3;
    RTC->ISR = RTC_ISR_INITF;
    archive_clock_set_utc_us(leap_end);
    TEST_ASSERT_EQUAL_UINT(3, ticks);
    TEST_ASSERT_EQUAL_HEX32(0x235959, RTC->TR);
    TEST_ASSERT_EQUAL_UINT(123456, RTC->BKP1R);
    TEST_ASSERT_NOT_EQUAL(0, RTC->BKP0R);
}
static void test_lse_resume_and_vbat_loss(void)
{
    ready_at = 1;
    archive_clock_prepare();
    RTC->ISR = RTC_ISR_INITF;
    archive_clock_set_utc_us(leap_end);
    TEST_ASSERT_EQUAL_HEX32(0x235959,RTC->TR);
    TEST_ASSERT_EQUAL_HEX32(0x248229,RTC->DR); /* 星期四=4，2024-02-29。 */
    TEST_ASSERT_EQUAL_UINT(123456,RTC->BKP1R);
    TEST_ASSERT_EQUAL_UINT(0,PWR->CR);
    /* 跨日但 VBAT 保持，复位清 RAM。硬件以 1/256 秒计数，恢复时加回校时余数。 */
    anchor = (archive_clock_snapshot_t){0};
    RTC->TR = 0;
    RTC->DR = 0x24a301;
    RTC->SSR = 127;
    TEST_ASSERT_FALSE(archive_clock_snapshot().utc_valid); /* 影子日历尚未同步。 */
    RTC->ISR = RTC_ISR_RSF;
    TEST_ASSERT_EQUAL_INT(CLI_OK, dispatch("time source"));
    TEST_ASSERT_EQUAL_STRING("RTC source=LSE calibrated=1\r\n", line);
    archive_clock_snapshot_t restored = archive_clock_snapshot();
    TEST_ASSERT_TRUE(restored.utc_valid);
    TEST_ASSERT_EQUAL_UINT64(leap_end + 1500000u,restored.utc_us);
    anchor = (archive_clock_snapshot_t){0};
    clock_rtc = (clock_host_rtc_t){0};
    TEST_ASSERT_FALSE(archive_clock_snapshot().utc_valid);
}
static void test_corrupt_or_interrupted_clock(void)
{
    ready_at = 1;
    archive_clock_prepare();
    RTC->ISR = RTC_ISR_INITF;
    archive_clock_set_utc_us(leap_end);
    anchor = (archive_clock_snapshot_t){0};
    RTC->ISR = RTC_ISR_RSF;
    RTC->DR = 0x248230; /* 2 月 30 日从不可信。 */
    TEST_ASSERT_FALSE(archive_clock_snapshot().utc_valid);
    RTC->DR = 0x248229;
    RTC->BKP2R ^= 1;
    TEST_ASSERT_FALSE(archive_clock_snapshot().utc_valid);
    increment = 100;
    archive_clock_set_utc_us(leap_end); /* 模拟 INITF 永不置位。 */
    TEST_ASSERT_EQUAL_UINT(0,RTC->BKP0R);
    TEST_ASSERT_TRUE(archive_clock_snapshot().utc_valid);
    anchor = (archive_clock_snapshot_t){0};
    TEST_ASSERT_FALSE(archive_clock_snapshot().utc_valid);
}
int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_wire_and_epoch);
    RUN_TEST(test_start_before_sync_wrap_and_resync);
    RUN_TEST(test_isr_monotonic_mask);
    RUN_TEST(test_conversion_boundaries);
    RUN_TEST(test_fresh_domain_and_timeout);
    RUN_TEST(test_legacy_lsi_and_early_stop);
    RUN_TEST(test_sync_before_rtc_selected);
    RUN_TEST(test_lse_resume_and_vbat_loss);
    RUN_TEST(test_corrupt_or_interrupted_clock);
    return UNITY_END();
}
