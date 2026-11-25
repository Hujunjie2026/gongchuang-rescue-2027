/** @file route_host.c @brief PC 与真实 C 路线、TIM6 和模拟 NOR 联调入口，见 test_nrf_run_firmware.py。 */
#include "route_runner.h"
#include "sample_log.h"
#include "run_store.h"
#include "motor.h"
#include "motor_hal/tim.h"

uint32_t motor_test_primask;
motor_test_timer_t motor_test_timer;
/** @brief 跨语言测试不并发保存参数，仲裁由独立的参数锁测试覆盖。 */
void params_wait_store_idle(void) { }

/** @brief 历史无线 64 B 档案回归夹具；使用真实旧格式 NOR，SLG1 另由 test_run_store 联测。 */
bool sample_log_begin(uint32_t id) { return run_store_begin(id); }
/** @brief 保留 47 s 回放的原路线记录及其确切 CRC、字节偏移和下载断点。 */
bool sample_log_route(const uint8_t data[64]) { return run_store_append(data, 64u); }
/** @brief 此夹具无并发传感器生产者，停车快照仍由路线状态机写入。 */
void sample_log_stop(void) {}
/** @brief 历史路线回放没有 TF 动态状态。 */
void sample_log_idle_media(uint8_t state) { (void)state; }
uint8_t sample_log_media_state(void) { return SAMPLE_MEDIA_ABSENT; }
/** @brief 历史格式只持久化完整/部分标志；真实擦写及中断恢复由 NOR 替身执行。 */
bool sample_log_finish(bool partial) { return run_store_finish(partial); }

/** @brief 主机从静止开始；NOR 初始化由 test_run_store 的 setUp 提供。 */
void route_host_start(void)
{
    TIM1->ARR = 999u;
    motor_stop_all();
    route_runner_init();
}

/** @brief 加速推进十个真实 1 ms 电机节拍并提交 HWT 观测；now 单位 ms，yaw 单位 0.01°。 */
void route_host_feedback(uint32_t now, int16_t yaw, int32_t wz, int32_t a, int32_t b)
{
    for (unsigned i = 0; i < 10; ++i)
        motor_tick_1ms();
    route_feedback_t f = {.hwt_valid = true, .imu_valid = true, .selftest_passed = true,
                          .yaw_cdeg = yaw, .wz_mdps = wz, .enc = {a,b}, .hwt_ms = now, .imu_us = now * 1000u};
    route_runner_tick(now, true, &f);
}

/** @brief 历史时间路线测试只注入航向；保留原有的零编码器和零角速条件。 */
void route_host_tick(uint32_t now, int16_t yaw)
{
    route_host_feedback(now, yaw, 0, 0, 0);
}
