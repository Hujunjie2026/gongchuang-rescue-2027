/**
 * @file telemetry.c
 * @brief telemetry 任务的实现，接口说明和依据见 telemetry.h。
 *
 * 射频配置来自 T7 实测（nrf-link.md §2）：频道 76（2.476 GHz）、2 Mbps、CRC 16 位、自动应答、静态 32 字节包、
 * 地址 11 22 33 44 55（按收发器 AT? 显示顺序写寄存器，即 0x11 为最低字节）。
 */
#include "telemetry.h"

#include <string.h>

#include "battery.h"
#include "cmsis_os.h"
#include "main.h"
#include "nrf24.h"
#include "nrf_msg.h"
#include "safety_task.h"
#include "selftest.h"
#include "time_us.h"
#include "vision_link.h"

/** 遥测周期（ms）：用户要求 20 Hz（system-design.md §10 范围 20–50 Hz） */
#define TLM_PERIOD_MS 50u
/** 任务栈：只用到一个 256 字节的帧解析器（静态分配）和几个 32 字节缓冲，不打印日志；512 个字（2 KB） */
#define TLM_STACK_BYTES (512u * 4u)
/** 等一包发完的超时（ms）：最多 16 次发送 × (间隔 1 ms + 包长约 0.2 ms) ≈ 19 ms，留到 30 ms */
#define TLM_TX_TIMEOUT_MS 30u
/** 等上电自检做完的最长时间（ms）：命令行任务在上电 150 ms 后开始自检，约 15 ms 做完 */
#define TLM_SELFTEST_WAIT_MS 2000u
/** 等待类循环的步长（ms） */
#define TLM_POLL_MS 10u
/** 射频配置失败后隔多久重试（ms） */
#define TLM_RETRY_MS 500u
/** 关闭链路时等任务释放射频的上限（ms）：任务每轮最多等一个周期 50 ms，再加上一轮里的发送
 *  （遥测 2 帧 + 应答，每帧最长 TLM_TX_TIMEOUT_MS），500 ms 足够 */
#define TLM_OFF_WAIT_MS 500u
/** 1 ms = 1000 µs */
#define US_PER_MS 1000u

/** 参数表（nrf-link.md §4）；本批都是只读，PARAM_SET 一律应答「未实现」 */
#define PARAM_ID_TLM_PERIOD_MS 0x0001u /**< 遥测周期，ms */
#define PARAM_ID_NRF_CHANNEL 0x0002u   /**< nRF 频道 */
#define PARAM_ID_NRF_PA_LEVEL 0x0003u  /**< GT-24 芯片输出功率档 0..3 */

/** 链路射频配置（T7 实测，见文件头） */
static const nrf24_cfg_t link_cfg = {
    .channel = 76,            // 2.476 GHz：RPD 扫描最干净、在 2.4835 GHz ISM 上限以内（T7）
    .rate = NRF24_RATE_2M,    // 收发器 AT? 回读 2 Mbps
    .crc_bytes = 2,           // 收发器 AT? 回读 16 位 CRC；8 位实测收不到
    .pa_level = 1,            // 芯片 −12 dBm + GT-24 PA 约 20 dB ≈ +8 dBm：场边 5 m 够用，待 4 m 实测（T7）
    .addr = {0x11, 0x22, 0x33, 0x44, 0x55}, // 收发器显示顺序 = 寄存器写入顺序（实测反序收不到）
    .auto_ack = true,         // 收发器用 Enhanced ShockBurst；不开自动应答两个方向都收不到（实测）
    .retries = 15,            // 收发器正在发 PC 的数据时收不到车的包；重发 5 次 × 0.5 ms 时
    .retry_delay = 3,         // 有 7.5% 的 PING 丢失，15 次 × 1 ms（ARD = (3 + 1) × 250 µs）实测 0 丢失（T7）
    .dyn_payload = false,     // 收发器只认静态包长（实测开动态包长收不到）
    .payload_len = NRF_PKT_LEN,
};

/** 对外发布的统计；任务每轮更新一次，读写都在 stats_lock 里 */
static telemetry_stats_t pub;
static osMutexId_t stats_lock;
static const osMutexAttr_t stats_lock_attr = {.name = "tlm_stats", .attr_bits = osMutexPrioInherit};

/** 任务私有：统计累加、帧解析器、发送序号 */
static telemetry_stats_t st;
static maix_rx_t prx;
static uint8_t tx_seq;

/** 链路开关与握手（同 vision_link 的做法）：enabled 由外部写；radio_idle 由任务在释放射频后置 true */
static volatile bool enabled = true;
static volatile bool radio_idle;
/** 吞吐量测试请求（ms，0 = 无请求）和清零请求 */
static volatile uint32_t burst_req_ms;
static volatile bool reset_req;

static const osThreadAttr_t tlm_attr = {
    .name = "telemetry",
    .stack_size = TLM_STACK_BYTES,
    .priority = osPriorityBelowNormal, // §10：telemetry 优先级「低」，但要高于命令行和心跳
};

/**
 * @brief 编码一帧、装成无线包并发出。
 * @param m 消息
 * @return 收到 ACK 返回 true
 *
 * 帧层与 MaixCAM2 链路相同（maix_link.h），每帧不超过一包（payload ≤ 22 字节）。只在本任务里调用。
 */
static bool send_msg(const nrf_msg_t *m)
{
    uint8_t payload[NRF_MSG_MAX_PAYLOAD];
    uint8_t frame[NRF_PKT_DATA_MAX];
    uint8_t pkt[NRF_PKT_LEN];

    // 消息 → payload → 帧 → 无线包；任何一步失败都是编程错误（长度超限），记为发送失败
    size_t n = nrf_msg_pack(m, payload, sizeof payload);
    size_t fn = (n > 0u) ? maix_frame_encode(m->id, tx_seq, payload, n, frame, sizeof frame) : 0u;
    if (fn == 0u || nrf_pkt_build(frame, fn, pkt) == 0u)
    {
        st.tx_fail++;
        return false;
    }
    tx_seq++;
    bool ok = nrf24_tx(pkt, NRF_PKT_LEN, TLM_TX_TIMEOUT_MS) == NRF24_TX_OK;
    if (ok)
    {
        st.tx_frames++;
    }
    else
    {
        st.tx_fail++;
    }
    return ok;
}

/**
 * @brief 查参数表。
 * @param id    参数编号
 * @param value 输出：当前值
 * @return 有这个参数返回 true
 *
 * 纯函数，可重入。
 */
static bool param_lookup(uint16_t id, int32_t *value)
{
    switch (id)
    {
        case PARAM_ID_TLM_PERIOD_MS:
            *value = (int32_t)TLM_PERIOD_MS;
            return true;
        case PARAM_ID_NRF_CHANNEL:
            *value = link_cfg.channel;
            return true;
        case PARAM_ID_NRF_PA_LEVEL:
            *value = link_cfg.pa_level;
            return true;
        default:
            return false;
    }
}

/**
 * @brief 帧解析器的回调：上行消息统一经 nrf_msg_accept 把关，再按类型应答。
 * @param msg_id  消息编号
 * @param seq     PC 的发送序号（帧层已用它统计丢帧）
 * @param payload 内容
 * @param len     字节数
 * @param ctx     未用
 *
 * 只在本任务里（maix_rx_feed 内）调用；应答直接在这里发出。
 */
static void on_frame(uint8_t msg_id, uint8_t seq, const uint8_t *payload, size_t len, void *ctx)
{
    (void)seq;
    (void)ctx;
    nrf_msg_t in;
    nrf_msg_t out;
    memset(&out, 0, sizeof out);

    // 唯一入口：比赛模式把关在解包之前（赛题禁止遥控，nrf-link.md §3）
    switch (nrf_msg_accept(safety_mode(), msg_id, payload, len, &in))
    {
        case NRF_RX_DENIED:
            st.rx_denied++;
            return;
        case NRF_RX_UNKNOWN:
            st.rx_unknown++;
            return;
        case NRF_RX_BAD_LEN:
            st.rx_bad_len++;
            return;
        case NRF_RX_OK:
        default:
            break;
    }

    // 合法消息按类型处理
    switch (in.id)
    {
        case NRF_MSG_PING:
            // 原样带回 PC 的序号和时间戳，加上车的时间；PC 据此算往返时间
            st.rx_ping++;
            out.id = NRF_MSG_PONG;
            out.u.pong = (nrf_pong_t){in.u.ping.seq, in.u.ping.pc_us, time_us()};
            (void)send_msg(&out);
            break;
        case NRF_MSG_PARAM_GET:
        {
            st.rx_param_get++;
            int32_t v = 0;
            bool known = param_lookup(in.u.param_get.id, &v);
            out.id = NRF_MSG_PARAM_VALUE;
            out.u.param_value = (nrf_param_value_t){in.u.param_get.id,
                                                    known ? NRF_PARAM_OK : NRF_PARAM_UNKNOWN,
                                                    known ? v : 0};
            (void)send_msg(&out);
            break;
        }
        case NRF_MSG_PARAM_SET:
        {
            // 本批不写参数（W25Q16 参数存储是后面的任务），只告诉 PC「未实现」或「没有这个参数」
            st.rx_param_set++;
            int32_t v = 0;
            bool known = param_lookup(in.u.param_set.id, &v);
            out.id = NRF_MSG_PARAM_VALUE;
            out.u.param_value = (nrf_param_value_t){
                in.u.param_set.id, known ? NRF_PARAM_NOT_IMPL : NRF_PARAM_UNKNOWN, 0};
            (void)send_msg(&out);
            break;
        }
        case NRF_MSG_CMD_DRIVE:
        case NRF_MSG_CMD_SERVO:
        case NRF_MSG_CMD_MODE:
        default:
            // 本批不接执行器：只计数，证明调试模式下收得到、比赛模式下被丢弃（rx_denied）
            st.rx_cmd++;
            break;
    }
}

/**
 * @brief 把 RX FIFO 里的包全部取出，有效数据依次喂给帧解析器。
 *
 * 收发器把 PC 的串口字节流切成 31 字节一包，一帧可能跨包，所以不假设一包一帧。只在本任务里调用。
 */
static void drain_rx(void)
{
    uint8_t pkt[NRF24_MAX_PAYLOAD];
    uint8_t n = 0;
    while (nrf24_rx_read(pkt, &n, NULL))
    {
        st.rx_pkts++;
        // 静态 32 字节包：取第 0 字节说明的有效数据；长度字节非法的包整包丢弃
        const uint8_t *data = NULL;
        size_t dn = (n == NRF_PKT_LEN) ? nrf_pkt_data(pkt, &data) : 0u;
        if (dn == 0u)
        {
            st.rx_bad_pkt++;
            continue;
        }
        maix_rx_feed(&prx, data, dn, on_frame, NULL);
    }
}

/**
 * @brief 发一对遥测：TLM_STATE、TLM_POWER。
 *
 * 只在本任务里调用。
 */
static void send_telemetry(void)
{
    nrf_msg_t m;
    memset(&m, 0, sizeof m);

    // TLM_STATE：模式、比赛已用时间、状态标志、链路计数（16 位回绕）
    uint32_t match_ms = 0;
    bool match = safety_match_elapsed_ms(&match_ms);
    vision_link_stats_t vs;
    vision_link_get_stats(&vs);
    uint8_t flags = 0;
    if (selftest_last_result() == SELFTEST_FAIL)
    {
        flags |= NRF_STATE_F_SELFTEST_FAIL;
    }
    if (vs.online)
    {
        flags |= NRF_STATE_F_VISION_ONLINE;
    }
    m.id = NRF_MSG_TLM_STATE;
    m.u.tlm_state = (nrf_tlm_state_t){
        .t_ms = (uint32_t)(time_us64() / US_PER_MS),
        .mode = match ? (uint8_t)MODE_MATCH : (uint8_t)MODE_DEBUG,
        .match_ms = match ? match_ms : 0u,
        .flags = flags,
        .rx_frames = (uint16_t)prx.stats.good_frames,
        .rx_denied = (uint16_t)st.rx_denied,
        .tx_fail = (uint16_t)st.tx_fail,
    };
    (void)send_msg(&m);

    // TLM_POWER：电池电压；5 V 还没有测量通道，填 0（nrf-link.md §3）
    battery_reading_t b;
    m.id = NRF_MSG_TLM_POWER;
    m.u.tlm_power = (nrf_tlm_power_t){battery_read(&b) ? (uint16_t)b.mv : 0u, 0u};
    (void)send_msg(&m);
}

/**
 * @brief 吞吐量测试：连续发 TEST_BURST 帧 ms 毫秒，结果记在 burst_* 统计里。
 * @param ms 时长
 *
 * 期间不收包、不发遥测（RX FIFO 满了会丢 PC 发来的包，测试本来就只测单向）。只在本任务里调用。
 */
static void run_burst(uint32_t ms)
{
    nrf_msg_t m;
    memset(&m, 0, sizeof m);
    m.id = NRF_MSG_TEST_BURST;
    st.burst_sent = 0;
    st.burst_ok = 0;
    uint32_t t0 = osKernelGetTickCount();
    // 进入比赛模式立即停止（台架测试不能延续到比赛中）；链路被关闭也立即停止（交出射频）
    while (osKernelGetTickCount() - t0 < ms && safety_mode() == MODE_DEBUG && enabled)
    {
        m.u.test_burst = (nrf_test_burst_t){st.burst_sent, time_us()};
        st.burst_sent++;
        st.burst_ok += send_msg(&m) ? 1u : 0u;
    }
    st.burst_ms = osKernelGetTickCount() - t0;
}

/**
 * @brief 把任务私有统计发布给 telemetry_get_stats。
 *
 * 只在本任务里调用（要拿 stats_lock，不能在中断里调用）。
 */
static void publish_stats(void)
{
    osMutexAcquire(stats_lock, osWaitForever);
    pub = st;
    pub.enabled = enabled;
    pub.frame = prx.stats;
    osMutexRelease(stats_lock);
}

/**
 * @brief telemetry 任务主体。
 * @param argument 未用
 *
 * 永不返回。
 */
static void telemetry_task(void *argument)
{
    (void)argument;

    // 第 1 步：等上电自检做完（自检要读 GT-24 的复位值，配置射频之后就读不到了）
    for (uint32_t w = 0; selftest_last_result() == SELFTEST_NOT_RUN && w < TLM_SELFTEST_WAIT_MS;
         w += TLM_POLL_MS)
    {
        osDelay(TLM_POLL_MS);
    }

    bool active = false;
    uint32_t next_tlm = osKernelGetTickCount();
    for (;;)
    {
        // 清零请求：在任务里执行，避免和累加交错；radio_ok 是状态不是计数，保留
        if (reset_req)
        {
            reset_req = false;
            bool radio_ok = st.radio_ok;
            memset(&st, 0, sizeof st);
            st.radio_ok = radio_ok;
            maix_rx_init(&prx);
        }

        // 链路关闭：交出射频所有权（CE 低、待机）后空转，等重新打开
        if (!enabled)
        {
            if (active)
            {
                nrf24_release();
                active = false;
            }
            radio_idle = true;
            publish_stats();
            osDelay(TLM_POLL_MS);
            continue;
        }

        // 刚打开（或配置失败后重试）：拿射频所有权（命令行实验命令可能还在用，拿不到就下一轮再试）、
        // 配置射频、进入接收
        if (!active)
        {
            radio_idle = false;
            if (!nrf24_acquire(TLM_POLL_MS))
            {
                publish_stats();
                continue;
            }
            st.radio_ok = nrf24_configure(&link_cfg) && nrf24_rx_start();
            if (!st.radio_ok)
            {
                // 配置失败：交出所有权（自检这时能做完整检查），过一会儿重试
                nrf24_release();
                publish_stats();
                osDelay(TLM_RETRY_MS);
                continue;
            }
            maix_rx_init(&prx);
            active = true;
            next_tlm = osKernelGetTickCount();
        }

        // 等 IRQ（收到包）或到下一次发遥测的时刻；超时后也取一次 FIFO，IRQ 漏了也不会丢包
        int32_t wait = (int32_t)(next_tlm - osKernelGetTickCount());
        if (wait > 0)
        {
            (void)nrf24_wait_irq((uint32_t)wait);
        }
        drain_rx();

        // 吞吐量测试请求（仅调试模式）
        uint32_t req = burst_req_ms;
        if (req != 0u)
        {
            burst_req_ms = 0;
            if (safety_mode() == MODE_DEBUG)
            {
                run_burst(req);
            }
            next_tlm = osKernelGetTickCount();
        }

        // 到点发一对遥测；落后超过一个周期（例如刚做完吞吐量测试）就从现在重新排，不补发
        uint32_t now = osKernelGetTickCount();
        if ((int32_t)(now - next_tlm) >= 0)
        {
            send_telemetry();
            next_tlm += TLM_PERIOD_MS;
            if ((int32_t)(now - next_tlm) >= (int32_t)TLM_PERIOD_MS)
            {
                next_tlm = now + TLM_PERIOD_MS;
            }
        }
        publish_stats();
    }
}

void telemetry_start(void)
{
    stats_lock = osMutexNew(&stats_lock_attr);
    if (stats_lock == NULL || osThreadNew(telemetry_task, NULL, &tlm_attr) == NULL)
    {
        Error_Handler();
    }
}

bool telemetry_enable(bool on)
{
    // 比赛模式下不允许关闭（命令行把关之后才切换到比赛模式的竞争情况在这里兜底）
    if (!on && safety_mode() == MODE_MATCH)
    {
        return false;
    }
    if (on)
    {
        enabled = true;
        return true;
    }
    // 关闭：先清 idle 再清 enabled，任务进入关闭分支、交出射频后把 idle 置 true；等到了才算成功
    radio_idle = false;
    enabled = false;
    for (uint32_t w = 0; !radio_idle && w < TLM_OFF_WAIT_MS; w++)
    {
        osDelay(1);
    }
    return radio_idle;
}

bool telemetry_is_enabled(void)
{
    return enabled;
}

bool telemetry_request_burst(uint32_t ms)
{
    if (!enabled || ms == 0u || ms > TELEMETRY_BURST_MS_MAX || safety_mode() != MODE_DEBUG)
    {
        return false;
    }
    burst_req_ms = ms;
    return true;
}

void telemetry_get_stats(telemetry_stats_t *out)
{
    osMutexAcquire(stats_lock, osWaitForever);
    *out = pub;
    osMutexRelease(stats_lock);
}

void telemetry_reset_stats(void)
{
    reset_req = true;
}
