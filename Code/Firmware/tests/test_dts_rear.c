/** @file test_dts_rear.c
 * @brief 用模拟开漏从机核对用户手册 V1.6 图 9(c/d) 的地址、方向、ACK 和连读顺序。
 */
#include "dts_rear.h"
#include "main.h"
#include "unity.h"

GPIO_TypeDef rear_test_port;
bool rear_test_clock;
static uint32_t tick_ms, timer_us, writes;
static uint16_t released;
static bool stuck_scl;
/* 恢复时独立按 SCL 实际上升沿释放 SDA；第十拍表示此次一直卡低。 */
static unsigned release_on_clock, recovery_clocks, recovery_stops;
static uint32_t writes_at_stop;
static uint32_t pause_ms;
/* 每次 SDA 采样时期望的主机输出和从机输出；各自的 1 表示释放。 */
static struct { bool master, slave; } samples[256];
static unsigned used, consumed;

/** @brief 每次测试前复位模拟时钟和 GPIO，给 PF3/PF4 独占开漏配置。 */
void setUp(void)
{
    rear_test_port = (GPIO_TypeDef){0x140u, 0x18u, 0u};
    rear_test_clock = true;
    released = 0x18u;
    used = consumed = writes = timer_us = 0u;
    tick_ms = UINT32_MAX - 10u; /* 首次可读时自然跨越 RTOS tick 回绕。 */
    stuck_scl = false;
    release_on_clock = recovery_clocks = recovery_stops = 0u;
    writes_at_stop = 0u;
    pause_ms = 0u;
}

/** @brief 所有预期位均应消费完，两条线在事务结束时均应释放。 */
void tearDown(void)
{
    TEST_ASSERT_EQUAL_UINT(used, consumed);
    TEST_ASSERT_EQUAL_HEX16(0x18u, released);
}

/** @brief 为驱动的半周期保持提供递增微秒数，主机单线程调用。 */
uint32_t time_us(void) { return timer_us++; }
/** @brief 返回本例控制的毫秒 tick。 */
uint32_t osKernelGetTickCount(void) { return tick_ms; }

/** @brief 替代 HAL，仅允许写 PF3/PF4；level 为开漏释放或拉低。 */
void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pins, GPIO_PinState level)
{
    TEST_ASSERT_EQUAL_PTR(GPIOF, port);
    tick_ms += pause_ms; /* 模拟任务在总线操作中被抢占一次。 */
    pause_ms = 0u;
    TEST_ASSERT_EQUAL_UINT(0u, pins & ~0x18u); /* 禁止顺带改同端口的 LED。 */
    ++writes;
    const uint16_t previous = released;
    if (level == GPIO_PIN_SET)
        released |= pins;
    else
        released &= (uint16_t)~pins;
    if (release_on_clock && !recovery_stops)
    {
        // 未发 STOP 前只准以释放的 SDA 打时钟；STOP 自己的 SCL 建立沿不算数据时钟。
        if (!(previous & GPIO_PIN_3) && (released & GPIO_PIN_3) && (released & GPIO_PIN_4))
        {
            ++recovery_clocks;
            TEST_ASSERT_TRUE(recovery_clocks <= 9u);
        }
        if ((previous & GPIO_PIN_4) && !(released & GPIO_PIN_4))
        {
            TEST_ASSERT_FALSE(released & GPIO_PIN_3); /* 恢复中不得先发 START。 */
        }
        if (!(previous & GPIO_PIN_4) && (released & GPIO_PIN_4) && (released & GPIO_PIN_3))
        {
            ++recovery_stops; /* SCL 高时释放 SDA，永久卡低时只能尝试 STOP。 */
            writes_at_stop = writes;
        }
    }
}

/** @brief 回读单根线，SCL 可注入卡低；SDA 高相检查主机位，并叠加从机的开漏响应。 */
GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pin)
{
    (void)port;
    if (pin == GPIO_PIN_3)
        return (released & pin) && !stuck_scl ? GPIO_PIN_SET : GPIO_PIN_RESET;
    // 恢复期间由卡线从机供电平；永久卡低即使主机尝试 STOP 也读不到高。
    if (release_on_clock && (!recovery_stops || recovery_clocks < release_on_clock))
        return (released & pin) && recovery_clocks >= release_on_clock ? GPIO_PIN_SET : GPIO_PIN_RESET;
    /* Unity 断言宏含 void return；在返回电平的替身中用带行号的失败入口。 */
    if (pin != GPIO_PIN_4 || !(released & GPIO_PIN_3) || consumed >= used)
        UnityFail("unexpected SDA read", __LINE__);
    if (samples[consumed].master != ((released & pin) != 0u))
        UnityFail("wrong master bit", __LINE__);
    return samples[consumed++].slave && (released & pin) ? GPIO_PIN_SET : GPIO_PIN_RESET;
}

/** @brief 向线路向量追加一拍；master、slave 为两端是否释放 SDA。 */
static void expect_bit(bool master, bool slave)
{
    TEST_ASSERT_LESS_THAN_UINT(sizeof samples / sizeof samples[0], used);
    samples[used].master = master;
    samples[used++].slave = slave;
}

/** @brief 追加一个字节及第九拍。value 为 0–255；ack 为真表示接收方拉低。 */
static void expect_byte(uint8_t value, bool from_master, bool ack)
{
    // 手册图 9：MSB 在前，发送方在数据后的第九拍释放。
    for (unsigned mask = 0x80u; mask; mask >>= 1u)
    {
        bool bit = (value & mask) != 0u;
        expect_bit(!from_master || bit, from_master || bit);
    }
    expect_bit(from_master || !ack, !from_master || !ack);
}

/** @brief 预测一次完整寄存器读操作，count 仅取 1 或 2。 */
static void expect_read(uint8_t reg, const uint8_t *bytes, unsigned count)
{
    expect_bit(true, true); /* START 前两线释放。 */
    expect_byte(0xA2, true, true);
    expect_byte(reg, true, true);
    expect_bit(true, true); /* 重复 START 前释放 SDA。 */
    expect_byte(0xA3, true, true);
    for (unsigned i = 0; i < count; ++i)
        expect_byte(bytes[i], false, i + 1u < count);
    expect_bit(true, true); /* STOP 后 SDA 为高。 */
}

/** @brief 期望正确身份后唯一的写事务为 0x02 ← 1，并验证 begin 成功。 */
static void begin_measurement(void)
{
    const uint8_t identity = 0x3B;
    expect_bit(true, true); /* 正常启动时检查空闲；恢复成功时检查 STOP。 */
    expect_read(0x03, &identity, 1u);
    expect_bit(true, true);
    expect_byte(0xA2, true, true);
    expect_byte(0x02, true, true);
    expect_byte(1u, true, true);
    expect_bit(true, true);
    TEST_ASSERT_TRUE(dts_rear_begin());
}

/** @brief GPIO 未配置、推挽、任一内部上下拉或时钟关闭时不得写 GPIO。 */
static void test_unsafe_pins(void)
{
    const GPIO_TypeDef bad[] = {{0, 0, 0}, {0x140, 8, 0}, {0x140, 16, 0},
                                {0x140, 24, 0x40}, {0x140, 24, 0x200}, {0x240, 24, 0}};
    for (unsigned i = 0; i < sizeof bad / sizeof bad[0]; ++i)
    {
        rear_test_port = bad[i];
        TEST_ASSERT_FALSE(dts_rear_begin());
    }
    rear_test_port = (GPIO_TypeDef){0x140, 24, 0};
    rear_test_clock = false;
    TEST_ASSERT_FALSE(dts_rear_begin());
    TEST_ASSERT_EQUAL_UINT32(0, writes);
}

/** @brief 错误身份只读不写；SCL 卡低也应立即退出。 */
static void test_wrong_device_and_stuck_bus(void)
{
    const uint8_t wrong = 0x00;
    expect_bit(true, true);
    expect_read(0x03, &wrong, 1u);
    TEST_ASSERT_FALSE(dts_rear_begin());
    stuck_scl = true;
    TEST_ASSERT_FALSE(dts_rear_begin());
}

/** @brief 从机在第四拍放开后应立即 STOP，再读身份并启动。 */
static void test_sda_released_during_recovery(void)
{
    release_on_clock = 4u;
    begin_measurement();
    TEST_ASSERT_EQUAL_UINT(4u, recovery_clocks);
    TEST_ASSERT_EQUAL_UINT(1u, recovery_stops);
}

/** @brief 从机一直拉低 SDA，只允许九个恢复时钟和一次 STOP 尝试。 */
static void test_sda_stays_low(void)
{
    release_on_clock = 10u;
    TEST_ASSERT_FALSE(dts_rear_begin());
    TEST_ASSERT_EQUAL_UINT(9u, recovery_clocks);
    TEST_ASSERT_EQUAL_UINT(1u, recovery_stops);
    TEST_ASSERT_EQUAL_UINT32(writes_at_stop, writes); /* STOP 后不得再寻址或发配置。 */
    uint16_t mm = 777;
    const uint32_t before = writes;
    TEST_ASSERT_FALSE(dts_rear_read(&mm));
    TEST_ASSERT_EQUAL_UINT32(before, writes);
    TEST_ASSERT_EQUAL_UINT16(777, mm);
}

/** @brief 第九拍才恢复仍须读身份；错误测试值不得引出启动写入。 */
static void test_last_clock_then_wrong_identity(void)
{
    const uint8_t wrong = 0x00;
    release_on_clock = 9u;
    expect_bit(true, true); /* STOP 后双方都释放 SDA，随后只允许读取测试寄存器。 */
    expect_read(0x03, &wrong, 1u);
    TEST_ASSERT_FALSE(dts_rear_begin());
    TEST_ASSERT_EQUAL_UINT(9u, recovery_clocks);
    TEST_ASSERT_EQUAL_UINT(1u, recovery_stops);
}

/** @brief 覆盖跨回绕的首帧、重复轮询、无目标原始值及 NACK 后保留调用方输出。 */
static void test_distance_and_freshness(void)
{
    uint16_t mm = 777;
    begin_measurement();
    tick_ms += 19u;
    TEST_ASSERT_FALSE(dts_rear_read(&mm));
    TEST_ASSERT_EQUAL_UINT16(777, mm);
    ++tick_ms;
    TEST_ASSERT_FALSE(dts_rear_read(NULL));
    const uint8_t distance[] = {0x03, 0x4B}; /* 843 mm，以 I²C 字节序传输。 */
    expect_read(0x00, distance, 2u);
    TEST_ASSERT_TRUE(dts_rear_read(&mm));
    TEST_ASSERT_EQUAL_UINT16(843, mm);
    TEST_ASSERT_FALSE(dts_rear_read(&mm));
    tick_ms += 20u;
    const uint8_t absent[] = {0xFF, 0xFF};
    expect_read(0x00, absent, 2u);
    TEST_ASSERT_TRUE(dts_rear_read(&mm));
    TEST_ASSERT_EQUAL_UINT16(UINT16_MAX, mm);
    tick_ms += 20u;
    pause_ms = 4u; /* 达到最快一帧的周期，这个被拉长的事务不得刷新旧值。 */
    expect_read(0x00, distance, 2u);
    TEST_ASSERT_FALSE(dts_rear_read(&mm));
    TEST_ASSERT_EQUAL_UINT16(UINT16_MAX, mm);
    tick_ms += 20u;
    expect_bit(true, true);
    expect_byte(0xA2, true, false); /* 地址 NACK：不继续输出寄存器或数据。 */
    expect_bit(true, true);
    TEST_ASSERT_FALSE(dts_rear_read(&mm));
    TEST_ASSERT_EQUAL_UINT16(UINT16_MAX, mm);
}

/** @brief 运行无硬件总线测试。 @return 失败数。 */
int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_unsafe_pins);
    RUN_TEST(test_wrong_device_and_stuck_bus);
    RUN_TEST(test_sda_released_during_recovery);
    RUN_TEST(test_sda_stays_low);
    RUN_TEST(test_last_clock_then_wrong_identity);
    RUN_TEST(test_distance_and_freshness);
    return UNITY_END();
}
