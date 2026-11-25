/** @file route_test.h @brief 开发路线的无线请求邮箱，协议见 nrf-link.md §3.2。 */
#ifndef ROUTE_TEST_H
#define ROUTE_TEST_H
#include <stdbool.h>
#include <stdint.h>
#include "route_runner.h"
/** @brief 启动唯一拥有路线及日志的静态任务，仅在应用初始化调用一次。 */
void route_test_start(void);
/** @brief KEY0 稳定松开后尝试启动；删除维护、停车或活动轮期间不排队。仅 safety 任务调用。 */
void route_test_key_start(void);
/** @brief 设置 KEY1 禁启并在按下时立即撤驱动、投递 STOP。held 为消抖电平，仅任务调用。 */
void route_test_key_stop(bool held);
struct archive_request;
/** @brief 有线 CLI 同步借出非空归档请求，只读查询让位于启停；COMMIT 从排队至完成禁止新 START。邮箱繁忙返回 false。 */
bool route_test_maintenance(struct archive_request *request);
/** @brief 遥测任务提交 22 字节启停请求；true 表示将有本事务回执，同类槽满返回 false。
 * START 领取期限 50 ms；STOP 匹配活动轮或通配时立即撤驱动，匹配等待轮时取消其启动。 */
bool route_test_request(const uint8_t request[22]);
/** @brief 遥测任务每次取一份 22 字节回执；抢占后 START/STOP 各有终态，无回复返回 false。 */
bool route_test_reply(uint8_t response[22]);
/** @brief 在任务上下文取最近一次已发布的路线快照；不访问 Flash 或路线邮箱。 */
route_status_t route_test_status(void);
#endif
