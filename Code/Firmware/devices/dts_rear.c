/** @file dts_rear.c
 * @brief 后侧 DTS6012M 专用软件 I²C。用户手册 V1.6 §8、§9.2、图 9(c/d)、§11：
 * https://www.paioutech.com/uploadfile/202503/face46b272f73f2.pdf
 * 从 0x00 连读 MSB、LSB，避免分两次寻址跨越测量更新。供电侧的 2.2 kΩ 上拉见 §8。
 * 以下总线函数均只供采集任务同步调用，不屏蔽中断，不轮询从机直到应答。
 */
#include "dts_rear.h"

#include <stddef.h>
#include "cmsis_os.h"
#include "main.h"
#include "time_us.h"

#define SCL GPIO_PIN_3
#define SDA GPIO_PIN_4
#define BUS_PINS (SCL | SDA)
#define ADDRESS_WRITE (0x51u << 1) /* §9.2：7 位器件地址，最低位 0 表示写。 */
#define ADDRESS_READ (ADDRESS_WRITE | 1u) /* 最低位 1 表示读。 */
#define REG_DISTANCE 0x00u
#define REG_CONTROL 0x02u
#define REG_TEST 0x03u
#define TEST_VALUE 0x3Bu
#define START_MEASUREMENT 1u
#define BUS_CLEAR_CLOCKS 9u /* 最多补齐一个数据字节及第九位应答。 */
#define HALF_PERIOD_US 5u /* 本机时序预算：高、低各至少 5 µs，速率不超过 100 kHz。 */
#define MAX_CORE_MHZ 168u /* STM32F407 当前最高主频，见固件 README §1.3。 */
#define FRAME_PERIOD_MS 20u /* §9.1.3.8：最低 50 fps，本项目 RTOS tick 为 1 ms。 */
#define MAX_READ_MS 4u /* §9.1.3.8：最高 250 fps；跨越一个最快帧周期的事务不发布。 */

static bool started;
static uint32_t last_tick;

/** @brief 确认两引脚已经由 CubeMX 配成普通开漏输出且均无上下拉；只读寄存器。 */
static bool pins_ready(void)
{
    // 关时钟时不读端口；只核对 PF3、PF4 的字段，GPIOF 还承载板载 LED。
    return __HAL_RCC_GPIOF_IS_CLK_ENABLED() &&
           (GPIOF->MODER & (GPIO_MODER_MODER3 | GPIO_MODER_MODER4)) ==
               (GPIO_MODER_MODER3_0 | GPIO_MODER_MODER4_0) && /* 01：普通输出。 */
           (GPIOF->OTYPER & BUS_PINS) == BUS_PINS &&          /* 1：开漏。 */
           (GPIOF->PUPDR & (GPIO_PUPDR_PUPDR3 | GPIO_PUPDR_PUPDR4)) == 0u; /* 00：无上下拉。 */
}

/** @brief 保持一个半周期；常态以 TIM2 微秒计数结束，计数停止也有固定迭代上限。 */
static void hold(void)
{
    const uint32_t start = time_us();
    // 每轮至少一条 NOP；兜底次数按最高主频保足 5 µs，不依赖中断给超时计数。
    for (unsigned i = 0; i < MAX_CORE_MHZ * HALF_PERIOD_US && time_us() - start < HALF_PERIOD_US; ++i)
    {
        __NOP();
    }
}

/** @brief 将指定线（SDA、SCL 或二者）拉低或释放。high 为真即高阻，由模块上拉。 */
static void drive(uint16_t pins, bool high)
{
    HAL_GPIO_WritePin(GPIOF, pins, high ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

/** @brief 读回单根线（SDA 或 SCL）的实际电平，高返回 true。 */
static bool high(uint16_t pin)
{
    return HAL_GPIO_ReadPin(GPIOF, pin) == GPIO_PIN_SET;
}

/** @brief 发 START 或重复 START。释放两线后必须实际空闲，失败时不主动拉低 SDA。 */
static bool start_condition(void)
{
    drive(SDA, true); /* 重复 START 前，先在 SCL 低时释放数据。 */
    hold();
    drive(SCL, true);
    hold();
    if (!high(SCL) || !high(SDA))
    {
        return false;
    }
    hold(); /* 从确认 SCL 已经升高起满足 START 建立时间。 */
    drive(SDA, false); /* SCL 高时 SDA 下降。 */
    hold();
    drive(SCL, false);
    return true;
}

/** @brief 发 STOP 并检查总线已释放；SCL 卡低时也释放两个输出，不再重试。 */
static bool stop_condition(void)
{
    drive(SCL, false);
    drive(SDA, false);
    hold();
    drive(SCL, true);
    hold();
    const bool clock_high = high(SCL);
    hold(); /* 从实际高电平起保持 STOP 建立时间，再释放 SDA。 */
    drive(SDA, true); /* SCL 高时 SDA 上升；即使失败也退出开漏下拉。 */
    hold();
    return clock_high && high(SDA) && high(SCL);
}

/** @brief 在单主机专用总线上检查空闲并按需恢复；仅在 pins_ready() 成功后由 begin 调用。
 * @return 总线原本空闲，或恢复后 STOP 已确认时返回 true；退出时主机释放两线。
 */
static bool prepare_bus(void)
{
    drive(BUS_PINS, true); /* 先释放两线，再判断是从机拉低还是主机自己的输出锁存为低。 */
    hold();
    if (!high(SCL))
    {
        return false; /* SCL 被拉低时开漏主机不能建立时钟。 */
    }
    if (high(SDA))
    {
        return true;
    }

    // 从机可能还停在前一笔读事务中；始终释放 SDA，只补它所需的时钟。
    for (unsigned pulse = 0; pulse < BUS_CLEAR_CLOCKS; ++pulse)
    {
        drive(SCL, false);
        hold();
        drive(SCL, true);
        hold();
        if (!high(SCL))
        {
            return false; /* SCL 未升高，本次不能形成 STOP；两根线均已释放。 */
        }
        hold(); /* 从 SCL 实际为高算起留足高相，再采样 SDA。 */
        if (high(SDA))
        {
            break;
        }
    }
    // 即使第九拍仍低也尝试一次 STOP；两线未能回高则禁止进入寄存器事务。
    return stop_condition();
}

/** @brief 产生一个时钟；release 为 SDA 释放标志；sample 返回高相采样。拉伸超预算则失败。 */
static bool clock_bit(bool release, bool *sample)
{
    drive(SDA, release); /* SCL 低时建立数据；读位和从机 ACK 均释放 SDA。 */
    hold();
    drive(SCL, true);
    hold();
    const bool clock_high = high(SCL); /* 短延展已覆盖在保持时间内，卡低立即结束。 */
    hold(); /* 从读回 SCL 高之后留足高相，避开释放边沿和从机数据变换。 */
    *sample = high(SDA);
    drive(SCL, false);
    return clock_high;
}

/** @brief MSB 先发送 0–255 单字节并核对从机的低电平 ACK；无重试。 */
static bool send_byte(uint8_t byte)
{
    bool sampled;
    for (unsigned mask = 0x80u; mask != 0u; mask >>= 1u) /* 从 bit7 到 bit0。 */
    {
        const bool bit = (byte & mask) != 0u;
        if (!clock_bit(bit, &sampled) || sampled != bit) /* 释放位被拉低会改变线上地址或数据。 */
        {
            return false;
        }
    }
    return clock_bit(true, &sampled) && !sampled; /* 第九拍释放 SDA，由从机应答。 */
}

/** @brief 读一个数据字节到 byte；more 为真发送 ACK 继续，否则 NACK 结束。 */
static bool receive_byte(uint8_t *byte, bool more)
{
    uint8_t value = 0u;
    bool sampled;
    for (unsigned bit = 0; bit < 8u; ++bit)
    {
        if (!clock_bit(true, &sampled)) /* 释放 SDA 供从机逐位输出。 */
        {
            return false;
        }
        value = (uint8_t)((value << 1u) | (unsigned)sampled); /* 先来的位权重大。 */
    }
    *byte = value;
    return clock_bit(!more, &sampled) && sampled == !more; /* ACK 为低，NACK 为高。 */
}

/** @brief 完成固定地址的单寄存器操作；写时 data 为一个字节，读时 count 为 1 或 2 字节。 */
static bool transfer(uint8_t reg, uint8_t *data, unsigned count, bool read)
{
    // 空闲检查失败时两线均为释放态，没有取得总线，不补发 STOP。
    if (!start_condition())
    {
        return false;
    }
    bool ok = send_byte(ADDRESS_WRITE) && send_byte(reg);
    if (ok && read)
    {
        ok = start_condition() && send_byte(ADDRESS_READ); /* 图 9：寄存器地址后重复 START。 */
        for (unsigned i = 0; ok && i < count; ++i)
        {
            ok = receive_byte(&data[i], i + 1u < count); /* 最后一个字节才回 NACK。 */
        }
    }
    else if (ok)
    {
        ok = send_byte(data[0]);
    }
    // 中途 NACK 也收尾，两根线回到高阻后才返回。
    return stop_condition() && ok;
}

bool dts_rear_begin(void)
{
    started = false; /* 每次重新识别；初始化失败后禁止借用上次成功状态。 */
    if (!pins_ready() || !prepare_bus())
    {
        return false;
    }
    uint8_t test;
    if (!transfer(REG_TEST, &test, 1u, true) || test != TEST_VALUE)
    {
        return false;
    }
    uint8_t enable = START_MEASUREMENT;
    started = transfer(REG_CONTROL, &enable, 1u, false); /* §11：仅给已识别的器件启动测量。 */
    last_tick = osKernelGetTickCount(); /* 首帧等待从写事务结束起算。 */
    return started;
}

bool dts_rear_read(uint16_t *mm)
{
    if (!pins_ready())
    {
        started = false; /* 重新配回开漏后也必须重新识别。 */
    }
    const uint32_t start_ms = osKernelGetTickCount();
    if (!started || mm == NULL || start_ms - last_tick < FRAME_PERIOD_MS)
    {
        return false;
    }
    uint8_t bytes[2];
    if (!transfer(REG_DISTANCE, bytes, sizeof bytes, true))
    {
        started = false; /* 可能发生掉电或接线断开，交给上层按重试周期重新识别。 */
        return false;
    }
    last_tick = osKernelGetTickCount();
    if (last_tick - start_ms >= MAX_READ_MS)
    {
        return false; /* 任务被抢占太久时丢弃这次读数，避免把很早读出的高字节标为新数据。 */
    }
    *mm = (uint16_t)(((uint16_t)bytes[0] << 8u) | bytes[1]); /* §11：高位先到，单位 mm。 */
    return true;
}
