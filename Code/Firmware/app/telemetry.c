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
#include "FreeRTOS.h"
#include "cmsis_os.h"
#include "hwt101.h"
#include "main.h"
#include "nrf24.h"
#include "nrf_diag.h"
#include "nrf_msg.h"
#include "params.h"
#include "route_test.h"
#include "safety_task.h"
#include "selftest.h"
#include "task.h"
#include "time_us.h"
#include "vision_link.h"

/** 遥测周期（ms），见 telemetry.h */
#define TLM_PERIOD_MS TELEMETRY_PERIOD_MS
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
 *  （遥测 1 帧 + 应答，每帧最长 TLM_TX_TIMEOUT_MS），500 ms 足够 */
#define TLM_OFF_WAIT_MS 500u
/** 1 ms = 1000 µs */
#define US_PER_MS 1000u
/** 订阅时每轮最多发一个诊断包，中间留 2 ms 收上行；发送失败后让出 20 ms。 */
#define DIAG_POLL_MS 2u
#define DIAG_BACKOFF_MS 20u
/** 每轮最多取三包（nRF RX FIFO 深度），连续重发也要给路线任务的完成应答留时隙。 */
#define TLM_RX_BATCH 3u
/** 链路射频配置（T7 实测，见文件头）；重发次数跟随参数表已受理的值。 */
static nrf24_cfg_t link_cfg = {
    .channel = TELEMETRY_CHANNEL, // 2.476 GHz：RPD 扫描最干净、在 2.4835 GHz ISM 上限以内（T7）
    .rate = NRF24_RATE_2M,    // 收发器 AT? 回读 2 Mbps
    .crc_bytes = 2,           // 收发器 AT? 回读 16 位 CRC；8 位实测收不到
    .pa_level = TELEMETRY_PA_LEVEL, // 芯片 −12 dBm + GT-24 PA 约 20 dB ≈ +8 dBm：场边 5 m 够用，待 4 m 实测（T7）
    .addr = {0x11, 0x22, 0x33, 0x44, 0x55}, // 收发器显示顺序 = 寄存器写入顺序（实测反序收不到）
    .auto_ack = true,         // 收发器用 Enhanced ShockBurst；不开自动应答两个方向都收不到（实测）
    .retries = TELEMETRY_DEFAULT_RETRIES, // 运行时取参数 0x0004（params.h）；收发器正在发 PC 的数据时收不到车的包；重发 5 次 × 0.5 ms 时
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

/** START、STOP 独立匹配执行任务回执；只由 telemetry 更新，重配射频时保留。 */
static nrf_route_exchange_t route_exchange;

static const osThreadAttr_t tlm_attr = {
    .name = "telemetry",
    .stack_size = TLM_STACK_BYTES,
    .priority = osPriorityBelowNormal, // §10：telemetry 优先级「低」，但要高于命令行和心跳
};

/**
 * @brief 编码一帧、装成无线包并发出。
 * @param m 消息
 * @return 射频 ACK 成功且本轮接收恢复检查通过时为 true。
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
    if (!st.radio_ok)
    {
        return false; /* 本轮已发现无法恢复接收，下轮重新配置。 */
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
    // 驱动尝试恢复 PRX，但其返回值只报告 TX。对路线应答、发送失败和周期状态做可检查的接收恢复。
    if (!ok || m->id == NRF_MSG_ROUTE_REPLY || m->id == NRF_MSG_TLM_STATE)
    {
        st.radio_ok = nrf24_rx_start();
    }
    if (m->id == NRF_MSG_ROUTE_REPLY && st.radio_ok)
    {
        osDelay(DIAG_POLL_MS); /* 半双工转向，至少让出一次接收时隙再争用信道。 */
    }
    return ok && st.radio_ok;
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
 * 路线邮箱与停等窗口处理同轮重传，见 nrf-link.md §3.2。
 */
static void on_frame(uint8_t msg_id, uint8_t seq, const uint8_t *payload, size_t len, void *ctx)
{
    (void)seq;
    (void)ctx;
    nrf_msg_t in;
    // 编号、长度、启停操作及其参数均通过后才投递。
    switch (nrf_msg_accept(safety_mode(), msg_id, payload, len, &in))
    {
        case NRF_RX_DENIED:
            st.rx_denied++;
            return;
        case NRF_RX_BAD_LEN:
            st.rx_bad_len++;
            return;
        case NRF_RX_OK:
            break;
        default:
            return;
    }

    nrf_msg_t out = {.id = NRF_MSG_ROUTE_REPLY};
    // 两种模式都只投递已通过白名单的预置启停。邮箱在临界区内捕获停车代数。
    st.rx_cmd++;
    bool respond = nrf_route_receive(&route_exchange, in.u.route, route_test_request, out.u.route);
    if (respond)
        (void)send_msg(&out);
}

/**
 * @brief 每轮最多处理一个 RX FIFO 容量的包，有效数据依次喂给帧解析器。
 *
 * 收发器把 PC 的串口字节流切成 31 字节一包，一帧可能跨包，所以不假设一包一帧。只在本任务里调用。
 */
static void drain_rx(void)
{
    uint8_t pkt[NRF24_MAX_PAYLOAD];
    uint8_t n = 0;
    for (unsigned i = 0; i < TLM_RX_BATCH && st.radio_ok && nrf24_rx_read(pkt, &n, NULL); ++i)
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
 * @brief 发一包遥测 TLM_STATE（v0.3 起电压也在里面）。
 * @return 状态包收到射频 ACK 时为真；失败时本轮不再发送附加航向包。
 *
 * 只在本任务里调用。
 */
static bool send_telemetry(void)
{
    nrf_msg_t m;
    memset(&m, 0, sizeof m);

    // TLM_STATE：模式、比赛已用时间、状态标志、链路计数（16 位回绕）、电池电压
    battery_reading_t b;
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
        .vbat_mv = battery_read(&b) ? (uint16_t)b.mv : 0u,
        .v5_mv = 0u, // 5 V 还没有测量通道，填 0（nrf-link.md §3）
        .cmd_exec = (uint16_t)st.cmd_exec,
    };
    return send_msg(&m);
}

/**
 * @brief 从驱动取最新有效航向，只下行；调试、比赛均可用，不需要电脑向车发命令。
 * @note 只在 telemetry 任务持有射频时调用，每个状态周期最多尝试一帧，不补发历史数据。
 */
static void send_heading(void)
{
    static uint32_t last_sample_ms;
    static bool have_sent;
    nrf_msg_t m = {.id = NRF_MSG_TLM_HWT101};
    nrf_hwt101_t *h = &m.u.hwt101;

    // 两类传感器读数都新鲜才发送；同一次采样不重复占用信道。
    if (hwt101_latest(&h->sample_ms, &h->yaw_cdeg, &h->wz_mdps) &&
        (!have_sent || h->sample_ms != last_sample_ms))
    {
        last_sample_ms = h->sample_ms;
        have_sent = true;
        (void)send_msg(&m);
    }
}

/**
 * @brief 吞吐量测试：连续发 TEST_BURST 帧 ms 毫秒，结果记在 burst_* 统计里。
 * @param ms 时长
 *
 * 每包间取 RX FIFO；一旦有路线操作在途，立即交还正常收发调度。只在本任务里调用。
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
    while (osKernelGetTickCount() - t0 < ms && safety_mode() == MODE_DEBUG && enabled && st.radio_ok)
    {
        drain_rx(); // 显式有线吞吐测试也必须给无线停车让路。
        if (nrf_route_pending(&route_exchange))
            break;
        // 吞吐量测试最长 10 s，超过看门狗时限，每包报到一次
        safety_wdg_checkin(WDG_TASK_TELEMETRY);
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
    pub.retries = link_cfg.retries;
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
        safety_wdg_checkin(WDG_TASK_TELEMETRY);
        osDelay(TLM_POLL_MS);
    }

    bool active = false;
    uint32_t next_tlm = osKernelGetTickCount();
    uint32_t next_diag = next_tlm;
    uint32_t status_period = TLM_PERIOD_MS;
    for (;;)
    {
        // 后台退避时仍定期向 safety 任务报到，IRQ 可提前唤醒收取上行。
        safety_wdg_checkin(WDG_TASK_TELEMETRY);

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
            nrf_diag_reset();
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
        if (active && !st.radio_ok)
        {
            // PRX 恢复失败也走原有的有界重配路径；路线结果缓存与射频所有权分开存放。
            nrf24_release();
            active = false;
        }
        if (!active)
        {
            radio_idle = false;
            if (!nrf24_acquire(TLM_POLL_MS))
            {
                publish_stats();
                continue;
            }
            // 重发次数取参数 0x0004（上电时已从 Flash 读回）
            int32_t retries = TELEMETRY_DEFAULT_RETRIES;
            (void)params_get(PARAM_NRF_RETRIES, &retries);
            link_cfg.retries = (uint8_t)retries;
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
            nrf_diag_reset();
            next_tlm = osKernelGetTickCount();
            next_diag = next_tlm;
            status_period = TLM_PERIOD_MS;
        }

        // 改重发次数的请求：只改 SETUP_RETR 一项也要整套重配（nrf24_configure 会先回到待机），配完回到接收
        int32_t retries;
        if (params_get(PARAM_NRF_RETRIES, &retries) && retries != link_cfg.retries)
        {
            // 直接读取已提交的值，避免独立的请求标志与参数表失步。
            link_cfg.retries = (uint8_t)retries;
            st.radio_ok = nrf24_configure(&link_cfg) && nrf24_rx_start();
            // 重配失败：交出射频、回到「未激活」，下一轮走正常的重新配置与重试流程
            if (!st.radio_ok)
            {
                nrf24_release();
                active = false;
                continue;
            }
        }

        // IRQ 可提前唤醒处理启停；每次只等到最近的状态或诊断时隙。
        uint32_t before_wait = osKernelGetTickCount();
        int32_t wait = (int32_t)(next_tlm - before_wait);
        int32_t diag_wait = (int32_t)(next_diag - before_wait);
        if (wait > diag_wait)
            wait = diag_wait;
        if (nrf_route_pending(&route_exchange) && wait > (int32_t)DIAG_POLL_MS)
            wait = DIAG_POLL_MS;
        if (wait > 0)
        {
            (void)nrf24_wait_irq((uint32_t)wait);
        }
        drain_rx();

        // 每轮先收上行，再取最多一个路线结果。Flash 慢时照常发状态、喂看门狗。
        if (nrf_route_pending(&route_exchange))
        {
            nrf_msg_t response = {.id = NRF_MSG_ROUTE_REPLY};
            if (route_test_reply(response.u.route) && nrf_route_complete(&route_exchange, response.u.route))
            {
                if (response.u.route[6] == 0u)
                    st.cmd_exec++; // 计工作任务成功受理的请求，传输层缓存重发不计。
                (void)send_msg(&response);
            }
        }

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

        // 状态优先，失败时降低后台负载。两条状态之间轮询各类诊断，过期帧不补发。
        uint32_t now = osKernelGetTickCount();
        if ((int32_t)(now - next_tlm) >= 0)
        {
            bool ok = send_telemetry();
            if (ok)
            {
                drain_rx();
                send_heading();
            }
            status_period = ok ? TLM_PERIOD_MS :
                (status_period < 4u * TLM_PERIOD_MS ? 2u * status_period : status_period);
            next_tlm = now + status_period;
            if (!ok)
                next_diag = next_tlm;
        }
        else if ((int32_t)(now - next_diag) >= 0)
        {
            nrf_msg_t msg;
            bool ok = !nrf_diag_next(now, &msg) || send_msg(&msg);
            next_diag = osKernelGetTickCount() + (ok ? DIAG_POLL_MS : DIAG_BACKOFF_MS);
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
    // 模式检查和开关写入不能被 safety 任务拆开，否则旧的关闭请求可能覆盖比赛重开。
    taskENTER_CRITICAL();
    if (!on && safety_mode() != MODE_DEBUG)
    {
        taskEXIT_CRITICAL();
        return false;
    }
    if (!on)
    {
        radio_idle = false; // 等任务交出射频后重新确认。
    }
    enabled = on;
    taskEXIT_CRITICAL();
    if (on)
    {
        return true;
    }
    // 不持临界区等射频释放；若比赛已重开链路，则关闭请求不算成功。
    for (uint32_t w = 0; !enabled && !radio_idle && w < TLM_OFF_WAIT_MS; w++)
    {
        osDelay(1);
    }
    return radio_idle && !enabled && safety_mode() == MODE_DEBUG;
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
