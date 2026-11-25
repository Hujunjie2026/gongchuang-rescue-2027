/** @file test_nrf24.c @brief 用 nRF24L01+ Rev 1.0 表 20、28 的 SPI/W1C 行为测试真实驱动。
 * 主机只模拟通道 0 和一个待收包。可在指定 SPI 事务注入一次失败，CE 由驱动实际控制。
 */
#include "nrf24.h"
#include "nrf_cmd.h"
#include "params.h"
#include "safety_task.h"
#include "telemetry.h"
#include "log.h"
#include "spi1.h"
#include "cmsis_os.h"
#include "time_us.h"
#include "unity.h"
#include <string.h>

enum { RX_DR = 0x40, TX_DS = 0x20, MAX_RT = 0x10, WRITE = 0x20,
       GET_WIDTH = 0x60, POP_RX = 0x61, PUT_TX = 0xa0, FLUSH_TX = 0xe1, FLUSH_RX = 0xe2 };
static const nrf24_cfg_t bridge = {
    .channel=76, .rate=NRF24_RATE_2M, .crc_bytes=2, .pa_level=1,
    .addr={0x11,0x22,0x33,0x44,0x55}, .auto_ack=true, .retries=15, .retry_delay=3, .payload_len=32
};
static uint8_t regs[32][5], packet[32], pending_rx, completion;
static bool ce, pending_tx, floating_status, ignore_dpl, spurious_irq;
static uint8_t tx_config;
static int fail_cmd, skip_matches;
static unsigned pulses, active_config_writes;
static uint32_t tick, micros, flags;
static uint8_t scheduled_event;
static unsigned printed_packets;
static uint32_t printed_at_ms;
GPIO_TypeDef radio_port;

/** @brief 单任务主机桩，等待 IRQ 时推进虚拟毫秒并公布待发包的终态，模拟漏掉下降沿。 */
uint32_t time_us(void) { return micros++; }
uint32_t osKernelGetTickCount(void) { return tick; }
osThreadId_t osThreadGetId(void) { return &radio_port; }
osMutexId_t osMutexNew(const osMutexAttr_t *attr) { (void)attr; return &radio_port; }
osStatus_t osMutexAcquire(osMutexId_t id, uint32_t ms) { (void)id; (void)ms; return osOK; }
osStatus_t osMutexRelease(osMutexId_t id) { (void)id; return osOK; }
uint32_t osThreadFlagsSet(osThreadId_t id, uint32_t bits) { (void)id; return flags |= bits; }
uint32_t osThreadFlagsClear(uint32_t bits)
{
    uint32_t before = flags;
    flags &= ~bits;
    return before;
}
uint32_t osThreadFlagsWait(uint32_t bits, uint32_t options, uint32_t timeout)
{
    (void)options;
    if (flags & bits)
        return osThreadFlagsClear(bits) & bits;
    // 等待开始 1 ms 后模拟芯片先锁存终态/到包，再由真实驱动 ISR 唤醒当前任务。
    if (scheduled_event && timeout)
    {
        ++tick;
        regs[NRF24_REG_STATUS][0] |= scheduled_event;
        if (scheduled_event == RX_DR)
            pending_rx = 32;
        else if (scheduled_event == TX_DS)
            pending_tx = false;
        scheduled_event = 0;
        nrf24_irq_from_isr();
        if (flags & bits)
            return osThreadFlagsClear(bits) & bits;
        --timeout; // ISR 未通知当前持有者时仍须等到截止，不能由桩替驱动唤醒。
    }
    if (spurious_irq)
    {
        spurious_irq = false;
        ++tick;
        nrf24_irq_from_isr();
        return osThreadFlagsClear(bits) & bits;
    }
    tick += timeout;
    regs[NRF24_REG_STATUS][0] |= completion;
    if (completion == TX_DS)
        pending_tx = false;
    return osFlagsErrorTimeout;
}
void Error_Handler(void) { TEST_FAIL_MESSAGE("unexpected Error_Handler"); }

/** @brief 通过公开 nrf 命令执行真实 listen；记录每个交付包的虚拟毫秒时刻。 */
int log_printf(const char *fmt, ...)
{
    if (strncmp(fmt, "rx t_ms=", 8) == 0)
    {
        ++printed_packets;
        printed_at_ms = tick;
    }
    return 0;
}
run_mode_t safety_mode(void) { return MODE_DEBUG; }
osStatus_t osDelay(uint32_t ms) { tick += ms; return osOK; }
bool telemetry_enable(bool on) { (void)on; return false; }
bool telemetry_request_burst(uint32_t ms) { (void)ms; return false; }
void telemetry_reset_stats(void) {}
void telemetry_get_stats(telemetry_stats_t *out) { *out = (telemetry_stats_t){0}; }
params_result_t params_set(uint16_t id, int32_t value)
{
    (void)id;
    (void)value;
    return PARAMS_UNKNOWN;
}

/** @brief PTX 模式的 CE 上升沿计为一次发射尝试；PRX 中的 CE 高仅开启接收。 */
void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState state)
{
    TEST_ASSERT_EQUAL_PTR(&radio_port, port);
    TEST_ASSERT_EQUAL_UINT16(NRF_CE_Pin, pin);
    if (!ce && state == GPIO_PIN_SET && !(regs[NRF24_REG_CONFIG][0] & 1u))
    {
        tx_config = regs[NRF24_REG_CONFIG][0];
        ++pulses;
    }
    ce = state == GPIO_PIN_SET;
}

/** @brief 模拟完整 SPI 帧。STATUS 写 1 清位，MAX_RT 保留 TX 负载，RX 读取弹出队首。 */
bool spi1_xfer(const spi1_dev_t *dev, const uint8_t *tx, uint8_t *rx, size_t len)
{
    (void)dev;
    uint8_t cmd = tx[0], reg = cmd & 0x1f;
    if (cmd == fail_cmd && skip_matches-- == 0)
    {
        fail_cmd = -1;
        return false;
    }
    memset(rx, 0, len);
    rx[0] = floating_status && cmd == 0xff ? 0xff : regs[NRF24_REG_STATUS][0];
    if (cmd < WRITE)
    {
        memcpy(rx + 1, regs[reg], len - 1);
        if (reg == NRF24_REG_FIFO_STATUS)
            rx[1] = pending_rx ? 0 : 1;
    }
    else if (cmd < 0x40)
    {
        if (reg == NRF24_REG_STATUS)
            regs[reg][0] &= ~tx[1];
        else if (!(ignore_dpl && reg == NRF24_REG_FEATURE))
            memcpy(regs[reg], tx + 1, len - 1);
        if (reg == NRF24_REG_CONFIG && ce)
            ++active_config_writes;
    }
    else if (cmd == GET_WIDTH)
        rx[1] = pending_rx;
    else if (cmd == FLUSH_RX || cmd == POP_RX)
    {
        pending_rx = 0;
        memset(rx + 1, 0x5a, len - 1);
    }
    else if (cmd == FLUSH_TX || cmd == PUT_TX)
        pending_tx = cmd == PUT_TX;
    return true;
}

/** @brief 每例从实测 USB 桥配置和 PRX 状态开始；累计诊断计数按前后差验证。 */
void setUp(void)
{
    memset(regs, 0, sizeof regs);
    ce = pending_tx = floating_status = ignore_dpl = spurious_irq = false;
    pending_rx = 0;
    scheduled_event = printed_packets = printed_at_ms = 0;
    pulses = active_config_writes = tick = flags = 0;
    fail_cmd = -1;
    skip_matches = 0;
    completion = TX_DS;
    nrf24_init();
    nrf24_create_lock();
    TEST_ASSERT_TRUE(nrf24_acquire(0));
    TEST_ASSERT_TRUE(nrf24_configure(&bridge));
    TEST_ASSERT_TRUE(nrf24_rx_start());
}
void tearDown(void) { nrf24_release(); }

/** @brief 检查桥的静态包长、重试、地址、CRC 和速率，以及漏 IRQ 后的实际 STATUS 终态。 */
static void bridge_and_pending_rx(void)
{
    TEST_ASSERT_EQUAL_HEX8(0x3f, regs[NRF24_REG_SETUP_RETR][0]);
    TEST_ASSERT_EQUAL_HEX8(0x0a, regs[NRF24_REG_RF_SETUP][0]);
    TEST_ASSERT_EQUAL_HEX8(76, regs[NRF24_REG_RF_CH][0]);
    TEST_ASSERT_EQUAL_HEX8(1, regs[NRF24_REG_EN_AA][0]);
    TEST_ASSERT_EQUAL_HEX8(0, regs[NRF24_REG_FEATURE][0]);
    TEST_ASSERT_EQUAL_HEX8(32, regs[NRF24_REG_RX_PW_P0][0]);
    TEST_ASSERT_EQUAL_MEMORY(bridge.addr, regs[NRF24_REG_RX_ADDR_P0], 5);
    TEST_ASSERT_EQUAL_MEMORY(bridge.addr, regs[NRF24_REG_TX_ADDR], 5);
    regs[NRF24_REG_STATUS][0] = RX_DR | MAX_RT;
    pending_rx = 32;
    TEST_ASSERT_EQUAL(NRF24_TX_OK, nrf24_tx(packet, 32, 30));
    TEST_ASSERT_EQUAL_HEX8(0x0f, regs[NRF24_REG_CONFIG][0]);
    TEST_ASSERT_EQUAL_HEX8(RX_DR, regs[NRF24_REG_STATUS][0]);
    TEST_ASSERT_TRUE(ce);
    TEST_ASSERT_TRUE(nrf24_rx_start());
    TEST_ASSERT_EQUAL_UINT(0, active_config_writes);
    TEST_ASSERT_EQUAL_UINT(1, pulses);
    TEST_ASSERT_EQUAL_HEX8(0x4e, tx_config); // PTX 只屏蔽 RX_DR，保留 TX_DS / MAX_RT IRQ。
}

/** @brief PRX 恢复写失败时不能拉高 PTX 的 CE 或报告整次操作成功。 */
static void prx_restore_error(void)
{
    fail_cmd = WRITE | NRF24_REG_CONFIG;
    skip_matches = 1;
    TEST_ASSERT_EQUAL(NRF24_TX_ERR, nrf24_tx(packet, 32, 30));
    TEST_ASSERT_FALSE(ce);
    TEST_ASSERT_EQUAL_UINT(1, pulses);
}

/** @brief MAX_RT 要丢弃原包，统计本包重试数并恢复接收；后续可正常发送。 */
static void max_rt_then_success(void)
{
    nrf24_counters_t before, after;
    nrf24_get_counters(&before);
    completion = MAX_RT;
    regs[NRF24_REG_OBSERVE_TX][0] = 0xaf;
    TEST_ASSERT_EQUAL(NRF24_TX_MAX_RT, nrf24_tx(packet, 32, 30));
    nrf24_get_counters(&after);
    TEST_ASSERT_EQUAL_UINT32(15, after.tx_retries-before.tx_retries);
    TEST_ASSERT_FALSE(pending_tx);
    TEST_ASSERT_TRUE(ce);
    completion = TX_DS;
    TEST_ASSERT_EQUAL(NRF24_TX_OK, nrf24_tx(packet, 32, 30));
}

/** @brief MAX_RT 后的 FLUSH_TX 失败时必须报告 SPI 错误，不能把残包当作已丢弃。 */
static void cleanup_error(void)
{
    completion = MAX_RT;
    fail_cmd = FLUSH_TX;
    skip_matches = 1;
    TEST_ASSERT_EQUAL(NRF24_TX_ERR, nrf24_tx(packet, 32, 30));
    TEST_ASSERT_TRUE(pending_tx);
    TEST_ASSERT_FALSE(ce);
}

/** @brief 读回 0xff 的保留位和成功位同时置位，不能当作射频 ACK。 */
static void invalid_status(void)
{
    floating_status = true;
    TEST_ASSERT_EQUAL(NRF24_TX_ERR, nrf24_tx(packet, 32, 30));
}

/** @brief 读取动态宽度失败不应清 FIFO；同一包能在下一次调用中取回。 */
static void width_read_retry(void)
{
    nrf24_cfg_t dynamic = bridge;
    dynamic.dyn_payload = true;
    TEST_ASSERT_TRUE(nrf24_configure(&dynamic));
    TEST_ASSERT_TRUE(nrf24_rx_start());
    fail_cmd = GET_WIDTH;
    pending_rx = 7;
    uint8_t len = 0;
    TEST_ASSERT_FALSE(nrf24_rx_read(packet, &len, NULL));
    TEST_ASSERT_TRUE(nrf24_rx_read(packet, &len, NULL));
    TEST_ASSERT_EQUAL_UINT8(7, len);
}

/** @brief RX_DR 清除失败也不应吞掉尚未向调用方交付的有效包。 */
static void rx_flag_retry(void)
{
    uint8_t len = 0;
    pending_rx = 32;
    regs[NRF24_REG_STATUS][0] = RX_DR;
    fail_cmd = WRITE | NRF24_REG_STATUS;
    bool got = nrf24_rx_read(packet, &len, NULL);
    if (!got)
        got = nrf24_rx_read(packet, &len, NULL);
    TEST_ASSERT_TRUE(got);
    TEST_ASSERT_EQUAL_UINT8(32, len);
    TEST_ASSERT_FALSE(nrf24_rx_read(packet, &len, NULL));
}

/** @brief FEATURE 写入被忽略时不能宣告动态包长已生效。 */
static void disabled_dynamic_width(void)
{
    nrf24_cfg_t dynamic = bridge;
    dynamic.dyn_payload = true;
    ignore_dpl = true;
    TEST_ASSERT_FALSE(nrf24_configure(&dynamic));
}

/** @brief 伪唤醒本身不能确认成功，截止时无终态则丢弃配置，迟到 TX_DS 不能确认下一包。 */
static void timeout_then_late_irq(void)
{
    completion = 0;
    spurious_irq = true;
    tick = UINT32_MAX - 2u;
    TEST_ASSERT_EQUAL(NRF24_TX_TIMEOUT, nrf24_tx(packet, 32, 8));
    TEST_ASSERT_EQUAL_UINT32(5, tick); // 经历一次 IRQ 与 tick 回绕，仍恰好等待 8 ms。
    TEST_ASSERT_FALSE(ce);
    regs[NRF24_REG_STATUS][0] = TX_DS;
    nrf24_irq_from_isr();
    TEST_ASSERT_FALSE(nrf24_rx_start());
    TEST_ASSERT_EQUAL(NRF24_TX_ERR, nrf24_tx(packet, 32, 8));
    TEST_ASSERT_TRUE(nrf24_configure(&bridge));
    completion = MAX_RT;
    TEST_ASSERT_EQUAL(NRF24_TX_MAX_RT, nrf24_tx(packet, 32, 8));
    TEST_ASSERT_FALSE(ce); // 从待机调用应恢复待机。
}

/** @brief 发送前无法清除旧 TX 标志，就不能装载新包或产生任何 PTX 脉冲。 */
static void setup_failure(void)
{
    fail_cmd = WRITE | NRF24_REG_STATUS;
    regs[NRF24_REG_STATUS][0] = TX_DS;
    TEST_ASSERT_EQUAL(NRF24_TX_ERR, nrf24_tx(packet, 32, 30));
    TEST_ASSERT_FALSE(pending_tx);
    TEST_ASSERT_EQUAL_UINT(0, pulses);
    TEST_ASSERT_TRUE(ce);
}

/** @brief PRX 运行时 CONFIG 意外回复位值，应要求整套重配，防止仅补写模式后误报在线。 */
static void unexpected_reset(void)
{
    regs[NRF24_REG_CONFIG][0] = NRF24_CONFIG_RESET;
    TEST_ASSERT_FALSE(nrf24_rx_start());
    TEST_ASSERT_FALSE(ce);
    TEST_ASSERT_FALSE(nrf24_rx_start());
    TEST_ASSERT_TRUE(nrf24_configure(&bridge));
    TEST_ASSERT_TRUE(nrf24_rx_start());
}

/** @brief PRX 后的下一次操作直接发包，芯片复位痕迹必须保留至整套配置重写。 */
static void reset_before_direct_tx(void)
{
    regs[NRF24_REG_CONFIG][0] = NRF24_CONFIG_RESET;
    regs[NRF24_REG_RF_CH][0] = 2; // 表 28：复位还会丢失应用频道。
    TEST_ASSERT_EQUAL(NRF24_TX_ERR, nrf24_tx(packet, 32, 30));
    TEST_ASSERT_EQUAL_HEX8(NRF24_CONFIG_RESET, regs[NRF24_REG_CONFIG][0]);
    TEST_ASSERT_FALSE(ce);
    TEST_ASSERT_FALSE(pending_tx);
    TEST_ASSERT_EQUAL_UINT(0, pulses);
    TEST_ASSERT_FALSE(nrf24_rx_start());
    TEST_ASSERT_EQUAL(NRF24_TX_ERR, nrf24_tx(packet, 32, 30));
    TEST_ASSERT_TRUE(nrf24_configure(&bridge));
    TEST_ASSERT_EQUAL_UINT8(bridge.channel, regs[NRF24_REG_RF_CH][0]);
    TEST_ASSERT_TRUE(nrf24_rx_start());
    TEST_ASSERT_EQUAL(NRF24_TX_OK, nrf24_tx(packet, 32, 30));
}

/** @brief 读原模式的 SPI 失败同样不能盖写 CONFIG 或发射。 */
static void unreadable_before_direct_tx(void)
{
    fail_cmd = NRF24_REG_CONFIG;
    TEST_ASSERT_EQUAL(NRF24_TX_ERR, nrf24_tx(packet, 32, 30));
    TEST_ASSERT_EQUAL_HEX8(0x0f, regs[NRF24_REG_CONFIG][0]);
    TEST_ASSERT_EQUAL_UINT(0, pulses);
    TEST_ASSERT_FALSE(ce);
    TEST_ASSERT_FALSE(nrf24_rx_start());
}

/** @brief TX_DS 和 IRQ 在第 1 ms 到达；30 ms 超时前完成且已恢复 PRX。 */
static void completion_irq_wakes_early(void)
{
    scheduled_event = TX_DS;
    completion = 0; // 超时路径不注入终态。
    TEST_ASSERT_EQUAL(NRF24_TX_OK, nrf24_tx(packet, 32, 30));
    TEST_ASSERT_EQUAL_UINT32(1, tick);
    TEST_ASSERT_TRUE(ce);
    TEST_ASSERT_EQUAL_HEX8(0x0f, regs[NRF24_REG_CONFIG][0]);
}

/** @brief listen 60 s，只给一次 RX IRQ；清 RX_DR 后弹包 SPI 失败，须在 20 ms 内复查。 */
static void listen_recovers_without_second_irq(void)
{
    char *args[] = {"nrf", "listen", "60000"};
    nrf24_release(); // CLI 自行取得射频所有权。
    scheduled_event = RX_DR;
    completion = 0;
    fail_cmd = POP_RX;
    TEST_ASSERT_EQUAL(CLI_OK, nrf_cmd(3, args));
    TEST_ASSERT_EQUAL_UINT(1, printed_packets);
    TEST_ASSERT_TRUE(printed_at_ms >= 1 && printed_at_ms - 1 <= 20);
    TEST_ASSERT_EQUAL_UINT32(60000, tick);
    TEST_ASSERT_FALSE(ce);
}

/** @brief 扫描的 PRX 设置失败时，不能在先前 PTX 配置下拉高 CE。 */
static void scan_mode_error(void)
{
    TEST_ASSERT_TRUE(nrf24_configure(&bridge));
    bool hit = false;
    fail_cmd = WRITE | NRF24_REG_CONFIG;
    TEST_ASSERT_FALSE(nrf24_rpd_sample(76, &hit));
    TEST_ASSERT_EQUAL_UINT(0, pulses);
}

/** @brief 仅当确实读到非法宽度才冲洗 RX FIFO，且只清 RX_DR。 */
static void corrupt_width(void)
{
    nrf24_cfg_t dynamic = bridge;
    dynamic.dyn_payload = true;
    TEST_ASSERT_TRUE(nrf24_configure(&dynamic));
    pending_rx = 33;
    regs[NRF24_REG_STATUS][0] = RX_DR | TX_DS;
    uint8_t len = 0;
    TEST_ASSERT_FALSE(nrf24_rx_read(packet, &len, NULL));
    TEST_ASSERT_EQUAL_UINT8(0, pending_rx);
    TEST_ASSERT_EQUAL_HEX8(TX_DS, regs[NRF24_REG_STATUS][0]);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(bridge_and_pending_rx);
    RUN_TEST(prx_restore_error);
    RUN_TEST(max_rt_then_success);
    RUN_TEST(cleanup_error);
    RUN_TEST(invalid_status);
    RUN_TEST(width_read_retry);
    RUN_TEST(rx_flag_retry);
    RUN_TEST(disabled_dynamic_width);
    RUN_TEST(timeout_then_late_irq);
    RUN_TEST(setup_failure);
    RUN_TEST(unexpected_reset);
    RUN_TEST(reset_before_direct_tx);
    RUN_TEST(unreadable_before_direct_tx);
    RUN_TEST(completion_irq_wakes_early);
    RUN_TEST(listen_recovers_without_second_irq);
    RUN_TEST(scan_mode_error);
    RUN_TEST(corrupt_width);
    return UNITY_END();
}
