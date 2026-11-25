/**
 * @file hwt101.c
 * @brief HWT101 串口驱动的实现，接口说明与依据见 hwt101.h。
 */
#include "hwt101.h"
#include "sample_log.h"
#include "time_us.h"

#include <string.h>

#include "cmsis_os.h"
#include "main.h"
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

/** 4 ms 对应 T5 实测 250 Hz；即使串口连续输入，每轮也最多处理 256 字节再让出 CPU。 */
#define HWT_SERVICE_MS 4u
#define HWT_DRAIN_BYTES 256u
/** 命令取得串口的最长等待：正常情况下只需等一次非阻塞解析。 */
#define HWT_LOCK_MS 30u
/** 两份数据均须在 250 ms 内：兼容原厂 10 Hz 的两个采样周期及少量调度抖动。 */
#define HWT_FRESH_MS 250u
/** 采集超过 50 ms 没调度时丢弃积压数据，不能给老帧打上当前的时间戳。 */
#define HWT_MAX_GAP_MS 50u

/** 所有解析状态和 USART3 读取都受同一互斥锁保护；无线取样只尝试拿锁，不等配置命令。 */
static osMutexId_t owner;
static const osMutexAttr_t owner_attr = {.name = "hwt_rx", .attr_bits = osMutexPrioInherit};
static const osThreadAttr_t worker_attr = {
    .name = "hwt", .stack_size = 1280u, .priority = osPriorityNormal, // 读 DMA，不格式化日志
};
static hwt101_parser_t parser;
static hwt101_gyro_t last_gyro;
static hwt101_angle_t last_angle;
static bool have_gyro;
static bool have_angle;
static uint32_t gyro_ms, angle_ms;
static uint32_t frame_count; /**< 从启动起累计的好帧；局部解析器为重新同步清零时仍保持单调（模 2^32）。 */
static uint32_t gyro_count, angle_count; /**< 各类好帧计数，用于读窗口内有无样本的独立判断。 */
static bool rx_ready;
static uint32_t cur_baud = HWT101_BAUD_A;

/**
 * @brief 解析器回调：按类型记下最新值。
 * @param f   帧
 * @param ctx 未用
 */
static void on_frame(const hwt101_frame_t *f, void *ctx)
{
    // 真实串口解帧时 buf 仍是完整且已校验的 11 字节；合成环回不进入档案。
    if (ctx && (f->type == HWT101_TYPE_GYRO || f->type == HWT101_TYPE_ANGLE))
        sample_log_capture(SAMPLE_HWT, time_us(), parser.buf, HWT101_FRAME_LEN);
    frame_count++;
    // 分开记录最后收到每种有效帧的时间；单边续报不能让另一种数据保鲜。
    if (hwt101_decode_gyro(f, &last_gyro))
    {
        have_gyro = true;
        gyro_count++;
        gyro_ms = osKernelGetTickCount();
    }
    else if (hwt101_decode_angle(f, &last_angle))
    {
        have_angle = true;
        angle_count++;
        angle_ms = osKernelGetTickCount();
    }
}

/**
 * @brief 改波特率并清零解析器（旧数据作废）。
 * @param baud 新波特率
 * @return 成功返回 true
 */
static bool set_baud(uint32_t baud)
{
    hwt101_init(&parser);
    have_gyro = false;
    have_angle = false;
    cur_baud = baud;
    rx_ready = uart_rx_set_baud(UART_PORT_3, baud);
    return rx_ready;
}

/** @brief 探测或合成帧环回期间独占 USART3；最多等待 timeout_ms 毫秒，仅返回好帧数。 */
static uint32_t poll_exclusive(uint32_t timeout_ms, bool physical)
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
        hwt101_feed(&parser, buf, n, on_frame, physical ? &parser : NULL);
    }
    return parser.stats.frames - before;
}

/** @brief 独立接收任务；argument 未用。正常采集只读 DMA，不会写入传感器配置。 */
static void worker(void *argument)
{
    (void)argument;
    uint8_t buf[HWT101_RX_CHUNK];
    uint32_t last = osKernelGetTickCount();
    for (;;)
    {
        // 持锁方若是 CLI，它会在结束时清理串口；绝不阻塞等待它读完或保存设置。
        if (osMutexAcquire(owner, 0u) == osOK)
        {
            uint32_t now = osKernelGetTickCount();
            if (!rx_ready)
            {
                // 首次分配流缓冲，或在 DMA 初始化失败后重新启动；不依赖设备应答。
                if (uart_rx_start(UART_PORT_3))
                {
                    (void)set_baud(cur_baud);
                }
            }
            else if (now - last > HWT_MAX_GAP_MS)
            {
                // 丢掉没法给出可信接收时刻的旧缓冲；后续等待两种新帧。
                (void)set_baud(cur_baud);
            }
            last = now;
            // 掉线后永久清除有效位，避免 32 位 tick 整圈回绕时旧值重新生效。
            have_gyro &= now - gyro_ms <= HWT_FRESH_MS;
            have_angle &= now - angle_ms <= HWT_FRESH_MS;
            for (size_t total = 0; rx_ready && total < HWT_DRAIN_BYTES;)
            {
                size_t n = uart_rx_read(UART_PORT_3, buf, sizeof buf, 0u);
                if (n == 0u)
                {
                    break;
                }
                hwt101_feed(&parser, buf, n, on_frame, &parser);
                total += n;
            }
            osMutexRelease(owner);
        }
        osDelay(HWT_SERVICE_MS);
    }
}

void hwt101_start(void)
{
    // 在调度开始前建立所有权锁和唯一常驻读者。
    owner = osMutexNew(&owner_attr);
    if (owner == NULL || osThreadNew(worker, NULL, &worker_attr) == NULL)
    {
        Error_Handler();
    }
}

bool hwt101_exclusive_begin(void)
{
    if (osMutexAcquire(owner, HWT_LOCK_MS) != osOK)
    {
        return false;
    }
    if (!rx_ready)
    {
        osMutexRelease(owner);
        return false;
    }
    return true;
}

bool hwt101_loopback_begin(void)
{
    if (!hwt101_exclusive_begin())
    {
        return false;
    }
    // 任何单路新鲜数据都说明 PD9 仍在接设备；不可向它发送测试字节。
    uint32_t now = osKernelGetTickCount();
    if ((have_angle && now - angle_ms <= HWT_FRESH_MS) ||
        (have_gyro && now - gyro_ms <= HWT_FRESH_MS))
    {
        osMutexRelease(owner);
        return false;
    }
    // 上电/串口不同步时，缓存可能还没有可用帧；再被动听一个探测窗口，有任何入站字节即拒绝。
    uint8_t b;
    if (uart_rx_read(UART_PORT_3, &b, 1u, HWT101_DETECT_MS) != 0u)
    {
        hwt101_feed(&parser, &b, 1u, on_frame, &parser);
        osMutexRelease(owner);
        return false;
    }
    return true;
}

void hwt101_exclusive_end(void)
{
    // 配置时积存的字节或环回合成帧都不能当作恢复后的实物样本。
    (void)set_baud(cur_baud);
    osMutexRelease(owner);
}

bool hwt101_latest(uint32_t *sample_ms, int16_t *yaw_cdeg, int32_t *wz_mdps)
{
    if (osMutexAcquire(owner, 0u) != osOK)
    {
        return false;
    }
    uint32_t now = osKernelGetTickCount();
    uint32_t angle_age = now - angle_ms;
    uint32_t gyro_age = now - gyro_ms;
    bool fresh = have_angle && have_gyro && angle_age <= HWT_FRESH_MS && gyro_age <= HWT_FRESH_MS;
    if (fresh)
    {
        // 取较早的主控收帧时刻，表示这一对数值里较老样本的真实年龄。
        *sample_ms = angle_age > gyro_age ? angle_ms : gyro_ms;
        *yaw_cdeg = (int16_t)hwt101_angle_cdeg(last_angle.yaw);
        *wz_mdps = hwt101_gyro_mdps(last_gyro.wz);
    }
    osMutexRelease(owner);
    return fresh;
}

uint32_t hwt101_poll(uint32_t timeout_ms, hwt101_gyro_t *gyro, hwt101_angle_t *angle,
                     bool *gyro_seen, bool *angle_seen)
{
    *gyro_seen = false;
    *angle_seen = false;
    // CLI 只观察采集任务的计数变化，等待时不占串口，无线仍可收到最新数据。
    if (osMutexAcquire(owner, HWT_LOCK_MS) != osOK)
    {
        return 0u;
    }
    uint32_t before = frame_count;
    uint32_t prev_gyro = gyro_count, prev_angle = angle_count;
    osMutexRelease(owner);
    osDelay(timeout_ms);
    if (osMutexAcquire(owner, HWT_LOCK_MS) != osOK)
    {
        return 0u;
    }
    // 即使读窗口后半段断线，先前确实收到过的帧仍应计入，并输出真正的末次读数。
    *gyro_seen = prev_gyro != gyro_count;
    *angle_seen = prev_angle != angle_count;
    if (gyro != NULL && *gyro_seen)
    {
        *gyro = last_gyro;
    }
    if (angle != NULL && *angle_seen)
    {
        *angle = last_angle;
    }
    uint32_t count = frame_count - before;
    osMutexRelease(owner);
    return count;
}

hwt101_stats_t hwt101_stats(void)
{
    hwt101_stats_t stats = {0};
    if (osMutexAcquire(owner, HWT_LOCK_MS) == osOK)
    {
        stats = parser.stats;
        osMutexRelease(owner);
    }
    return stats;
}

bool hwt101_detect_baud(uint32_t *baud)
{
    static const uint32_t cands[2] = {HWT101_BAUD_A, HWT101_BAUD_B};
    // 依次试：先规格书的 115200，再寄存器表的 9600
    for (int i = 0; i < 2; i++)
    {
        if (set_baud(cands[i]) && poll_exclusive(HWT101_DETECT_MS, true) >= HWT101_DETECT_MIN_FRAMES)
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
    // 9600 带不动高速档：先在 9600 下解锁、改 BAUD = 115200，切到 115200 再保存（协议：解锁后 10 s 内保存）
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
    // 保留旧命令名 rate200；RRATE=0x0B 在这只真件实测约 250 Hz/类（T5）。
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
    return poll_exclusive(200u, false);
}

bool hwt101_loopback_test(uint32_t *ok_115200, uint32_t *ok_9600)
{
    *ok_115200 = set_baud(HWT101_BAUD_A) ? loop_once() : 0u;
    *ok_9600 = set_baud(HWT101_BAUD_B) ? loop_once() : 0u;
    (void)set_baud(HWT101_BAUD_A);
    return *ok_115200 == HWT101_LOOP_FRAMES && *ok_9600 == HWT101_LOOP_FRAMES;
}
