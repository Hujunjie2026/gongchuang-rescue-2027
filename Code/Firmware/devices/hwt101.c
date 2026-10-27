/**
 * @file hwt101.c
 * @brief HWT101 串口驱动的实现，接口说明与依据见 hwt101.h。
 */
#include "hwt101.h"

#include <string.h>

#include "cmsis_os.h"
#include "uart_rx.h"
#include "uart_tx.h"

/** 两个候选波特率（规格书默认 115200；寄存器表 BAUD 默认 0x0002 = 9600） */
#define HWT101_BAUD_A 115200u
#define HWT101_BAUD_B 9600u
/** 解锁后、写寄存器前的等待（ms）：协议示例「解锁 → 延时 200 ms」 */
#define HWT101_UNLOCK_DELAY_MS 200u
/** 写寄存器后、保存前的等待（ms）：协议示例 100–500 ms，统一取 500 */
#define HWT101_WRITE_DELAY_MS 500u
/** 发送超时（ms）：5 字节在 9600 下约 5 ms */
#define HWT101_TX_TIMEOUT_MS 20u
/** 每次从流缓冲区取的最大字节数 */
#define HWT101_RX_CHUNK 64u
/** 环回自检每个波特率发的帧数（0x52、0x53 交替） */
#define HWT101_LOOP_FRAMES 6u

/** 解析器与最新数据（只在命令行任务里用，见 hwt101.h） */
static hwt101_parser_t parser;
static hwt101_gyro_t last_gyro;
static hwt101_angle_t last_angle;
static bool have_gyro;
static bool have_angle;
static uint32_t cur_baud = HWT101_BAUD_A;

/**
 * @brief 解析器回调：按类型记下最新值。
 * @param f   帧
 * @param ctx 未用
 */
static void on_frame(const hwt101_frame_t *f, void *ctx)
{
    (void)ctx;
    have_gyro |= hwt101_decode_gyro(f, &last_gyro);
    have_angle |= hwt101_decode_angle(f, &last_angle);
}

bool hwt101_open(void)
{
    hwt101_init(&parser);
    return uart_rx_start(UART_PORT_3);
}

/**
 * @brief 改波特率并清零解析器（旧数据作废）。
 * @param baud 新波特率
 * @return 成功返回 true
 */
static bool set_baud(uint32_t baud)
{
    hwt101_init(&parser);
    cur_baud = baud;
    return uart_rx_set_baud(UART_PORT_3, baud);
}

uint32_t hwt101_poll(uint32_t timeout_ms, hwt101_gyro_t *gyro, hwt101_angle_t *angle)
{
    uint8_t buf[HWT101_RX_CHUNK];
    uint32_t before = parser.stats.frames;
    have_gyro = false;
    have_angle = false;
    uint32_t t0 = osKernelGetTickCount();
    // 在时限内不断取数据喂解析器；每次最多等剩余时间
    for (;;)
    {
        uint32_t used = osKernelGetTickCount() - t0;
        if (used >= timeout_ms)
        {
            break;
        }
        size_t n = uart_rx_read(UART_PORT_3, buf, sizeof buf, timeout_ms - used);
        hwt101_feed(&parser, buf, n, on_frame, NULL);
    }
    if (gyro != NULL && have_gyro)
    {
        *gyro = last_gyro;
    }
    if (angle != NULL && have_angle)
    {
        *angle = last_angle;
    }
    return parser.stats.frames - before;
}

hwt101_stats_t hwt101_stats(void)
{
    return parser.stats;
}

bool hwt101_detect_baud(uint32_t *baud)
{
    static const uint32_t cands[2] = {HWT101_BAUD_A, HWT101_BAUD_B};
    // 依次试：先规格书的 115200，再寄存器表的 9600
    for (int i = 0; i < 2; i++)
    {
        if (set_baud(cands[i]) && hwt101_poll(HWT101_DETECT_MS, NULL, NULL) >= HWT101_DETECT_MIN_FRAMES)
        {
            *baud = cands[i];
            return true;
        }
    }
    *baud = 0;
    (void)set_baud(HWT101_BAUD_A);
    return false;
}

/**
 * @brief 发一条写寄存器命令。
 * @param reg 寄存器
 * @param val 值
 * @return 发出返回 true
 */
static bool write_reg(uint8_t reg, uint16_t val)
{
    uint8_t cmd[HWT101_CMD_LEN];
    hwt101_build_write(reg, val, cmd);
    return uart_tx_send(UART_PORT_3, cmd, sizeof cmd, HWT101_TX_TIMEOUT_MS);
}

/**
 * @brief 带解锁、保存的设置流程：解锁 → 200 ms → 写 → 500 ms → 保存。
 * @param reg 寄存器
 * @param val 值
 * @return 三条命令都发出返回 true
 */
static bool write_setting(uint8_t reg, uint16_t val)
{
    if (!write_reg(HWT101_REG_KEY, HWT101_KEY_UNLOCK))
    {
        return false;
    }
    osDelay(HWT101_UNLOCK_DELAY_MS);
    if (!write_reg(reg, val))
    {
        return false;
    }
    osDelay(HWT101_WRITE_DELAY_MS);
    return write_reg(HWT101_REG_SAVE, 0u);
}

bool hwt101_config_200hz(void)
{
    // 9600 带不动 200 Hz：先在 9600 下解锁、改 BAUD = 115200，切到 115200 再保存（协议：解锁后 10 s 内保存）
    if (cur_baud == HWT101_BAUD_B)
    {
        if (!write_reg(HWT101_REG_KEY, HWT101_KEY_UNLOCK))
        {
            return false;
        }
        osDelay(HWT101_UNLOCK_DELAY_MS);
        if (!write_reg(HWT101_REG_BAUD, HWT101_BAUD_115200))
        {
            return false;
        }
        osDelay(HWT101_WRITE_DELAY_MS);
        if (!set_baud(HWT101_BAUD_A) || !write_reg(HWT101_REG_SAVE, 0u))
        {
            return false;
        }
        osDelay(HWT101_WRITE_DELAY_MS);
    }
    // 输出速率 200 Hz（RRATE = 0x0B）
    return write_setting(HWT101_REG_RRATE, HWT101_RRATE_200HZ);
}

bool hwt101_gyro_cal(bool start)
{
    // AGV 推荐流程：不需要解锁和保存
    return write_reg(HWT101_REG_GYRO_CAL, start ? HWT101_GYRO_CAL_START : HWT101_GYRO_CAL_STOP);
}

bool hwt101_zero_yaw(void)
{
    return write_setting(HWT101_REG_CALIYAW, 0u);
}

/**
 * @brief 组一个合成数据帧（环回自检用）。
 * @param type 帧类型
 * @param d    4 个值
 * @param out  输出 11 字节
 */
static void make_frame(uint8_t type, const int16_t d[4], uint8_t out[HWT101_FRAME_LEN])
{
    out[0] = HWT101_HEAD;
    out[1] = type;
    // 4 个 int16 小端，最后一字节是前 10 字节的和
    for (int k = 0; k < 4; k++)
    {
        out[2 + 2 * k] = (uint8_t)((uint16_t)d[k] & 0xFFu);
        out[3 + 2 * k] = (uint8_t)((uint16_t)d[k] >> 8);
    }
    uint8_t s = 0;
    for (unsigned i = 0; i < HWT101_FRAME_LEN - 1u; i++)
    {
        s = (uint8_t)(s + out[i]);
    }
    out[HWT101_FRAME_LEN - 1u] = s;
}

/**
 * @brief 在当前波特率下发 HWT101_LOOP_FRAMES 帧再收回。
 * @return 收回的好帧数
 */
static uint32_t loop_once(void)
{
    uint8_t f[HWT101_FRAME_LEN];
    // 官方格式的两种帧：0x52 = 0 | RWz | Wz | 0，0x53 = 0 | 0 | Yaw | 版本号
    const int16_t g[4] = {0, -1638, 1638, 0};
    const int16_t a[4] = {0, 0, 16384, 0x03EA};
    hwt101_init(&parser);
    for (uint32_t i = 0; i < HWT101_LOOP_FRAMES; i++)
    {
        make_frame((i & 1u) ? HWT101_TYPE_ANGLE : HWT101_TYPE_GYRO, (i & 1u) ? a : g, f);
        if (!uart_tx_send(UART_PORT_3, f, sizeof f, HWT101_TX_TIMEOUT_MS))
        {
            return 0;
        }
    }
    // 9600 下 66 字节约 70 ms，留 200 ms
    return hwt101_poll(200u, NULL, NULL);
}

bool hwt101_loopback_test(uint32_t *ok_115200, uint32_t *ok_9600)
{
    *ok_115200 = set_baud(HWT101_BAUD_A) ? loop_once() : 0u;
    *ok_9600 = set_baud(HWT101_BAUD_B) ? loop_once() : 0u;
    (void)set_baud(HWT101_BAUD_A);
    return *ok_115200 == HWT101_LOOP_FRAMES && *ok_9600 == HWT101_LOOP_FRAMES;
}
