/** @file test_sen0628_read.c
 * @brief 用连续 I²C 应答检查读帧边界，依据 DFRobot_MatrixLidar 058db6ca 的 recvPacket。
 */
#include "cmsis_os2.h"
#include "sen0628.h"
#include "unity.h"

#include <string.h>

static const uint8_t *response;
static size_t remaining;
static uint32_t tick;

/** @brief 每例开始前重置模拟时钟及应答队列，仅供主机串行测试。 */
void setUp(void)
{
    tick = 0;
    remaining = 0;
}

/** @brief 测试结束，无动态资源。 */
void tearDown(void) {}

/** @brief 返回模拟毫秒 tick，仅由驱动调用。 */
uint32_t osKernelGetTickCount(void) { return tick; }

/** @brief 推进模拟时钟 ticks 毫秒，返回成功，无实际等待。 */
osStatus_t osDelay(uint32_t ticks)
{
    tick += ticks;
    return osOK;
}

/** @brief 核对主机发往点阵模块的事务，参数单位及范围同 i2c_bus.h。 */
i2c_bus_result_t i2c_bus_write(i2c_bus_t bus, uint8_t addr7, const uint8_t *buf,
                               size_t len, uint32_t timeout_ms)
{
    TEST_ASSERT_EQUAL_INT(I2C_BUS_2, bus);
    TEST_ASSERT_EQUAL_HEX8(SEN0628_I2C_ADDR, addr7);
    TEST_ASSERT_NOT_NULL(buf);
    TEST_ASSERT_TRUE(len >= 4u && timeout_ms > 0u);
    return I2C_BUS_OK;
}

/** @brief 顺序提供队列里的 len 字节；超出队列返回超时，参数约束同 i2c_bus.h。 */
i2c_bus_result_t i2c_bus_read(i2c_bus_t bus, uint8_t addr7, uint8_t *buf, size_t len,
                              uint32_t timeout_ms)
{
    TEST_ASSERT_EQUAL_INT(I2C_BUS_2, bus);
    TEST_ASSERT_EQUAL_HEX8(SEN0628_I2C_ADDR, addr7);
    TEST_ASSERT_TRUE(len <= SEN0628_CHUNK && timeout_ms > 0u);
    if (len > remaining)
    {
        return I2C_BUS_TIMEOUT;
    }
    memcpy(buf, response, len);
    response += len;
    remaining -= len;
    return I2C_BUS_OK;
}

/** @brief ALLData 失败不发布距离，紧接的 SETMODE 必须从自身状态字节开始。 */
static void test_failed_read_then_set_mode(void)
{
    const uint8_t replies[] = {0x63, 2, 1, 0, 6, 0x53, 1, 0, 0};
    uint16_t mm[SEN0628_ZONES_8X8] = {843};
    response = replies;
    remaining = sizeof replies;
    TEST_ASSERT_EQUAL_INT(I2C_BUS_ERR, sen0628_read_8x8(mm));
    TEST_ASSERT_EQUAL_UINT16(843, mm[0]);
    TEST_ASSERT_EQUAL_size_t(4, remaining); /* 第二笔事务开始前，错误码也应已读完。 */
    TEST_ASSERT_EQUAL_INT(I2C_BUS_OK, sen0628_set_8x8());
    TEST_ASSERT_EQUAL_size_t(0, remaining);
}

/** @brief 等待标志和未知状态后紧接完整点阵，首点 500 mm、末点 4000 为无效原码。 */
static void test_poll_until_matrix_header(void)
{
    const uint8_t replies[6 + 128] = {0xFF, 0x00, 0x53, 2, 128, 0, 0xF4, 0x01,
                                      [132] = 0xA0, [133] = 0x0F};
    uint16_t mm[SEN0628_ZONES_8X8];
    response = replies;
    remaining = sizeof replies;
    TEST_ASSERT_EQUAL_INT(I2C_BUS_OK, sen0628_read_8x8(mm));
    TEST_ASSERT_EQUAL_UINT16(500, mm[0]);
    TEST_ASSERT_EQUAL_UINT16(4000, mm[63]);
    TEST_ASSERT_EQUAL_size_t(0, remaining);
}

/** @brief 合法状态始终未出现时超时退出，保留调用方的原始距离。 */
static void test_unrecognized_status_times_out(void)
{
    // 预留超过轮询上限的未知状态，核实结束原因是等待期限而非读空队列。
    const uint8_t noise[64] = {0};
    uint16_t mm[SEN0628_ZONES_8X8] = {843};
    response = noise;
    remaining = sizeof noise;
    TEST_ASSERT_EQUAL_INT(I2C_BUS_TIMEOUT, sen0628_read_8x8(mm));
    TEST_ASSERT_TRUE(remaining > 0 && remaining < sizeof noise);
    TEST_ASSERT_EQUAL_UINT16(843, mm[0]);
}

/** @brief 主机串行执行驱动回归，返回 Unity 失败数。 */
int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_failed_read_then_set_mode);
    RUN_TEST(test_poll_until_matrix_header);
    RUN_TEST(test_unrecognized_status_times_out);
    return UNITY_END();
}
