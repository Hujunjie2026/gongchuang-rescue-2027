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
#include "hwt101.h"
#include "main.h"
#include "motor.h"
#include "nrf24.h"
#include "nrf_diag.h"
#include "nrf_msg.h"
#include "params.h"
#include "safety_task.h"
#include "selftest.h"
#include "time_us.h"
#include "vision_link.h"

/** 遥测周期（ms），见 telemetry.h */
#define TLM_PERIOD_MS TELEMETRY_PERIOD_MS
/** 收到 PC 消息后暂停发遥测的时间（ms）：用户 E 项要求 50 ms。PC 等应答 30 ms、重发前再随机等 5–25 ms，
 *  静默窗口覆盖了大部分重发时刻，车不在这时占用信道（nrf-link.md §5） */
#define TLM_QUIET_MS 50u
/** 静默窗口最多让一包遥测顺延多久（ms）：命令超过 20 Hz 时静默窗口会一直被续上，加上限保证遥测不断 */
#define TLM_QUIET_MAX_DEFER_MS 200u
/** 车端自动重发次数上限（SETUP_RETR.ARC 4 位，nRF24L01+ 手册 Table 28） */
#define TLM_RETRIES_MAX 15u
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

// PARAM_VALUE.status 直接用 params_set 的结果：两边的数值必须一致（nrf-link.md §4）
_Static_assert(PARAMS_OK == NRF_PARAM_OK && PARAMS_UNKNOWN == NRF_PARAM_UNKNOWN &&
                   PARAMS_READ_ONLY == NRF_PARAM_READ_ONLY && PARAMS_OUT_OF_RANGE == NRF_PARAM_OUT_OF_RANGE,
               "params_result_t must match NRF_PARAM_*");

/** 链路射频配置（T7 实测，见文件头）；retries 可由 telemetry_set_retries 在运行时改（E 项实测） */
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
/** 改重发次数的请求（0..15；RETRIES_NO_REQ = 无请求），由任务执行 */
#define RETRIES_NO_REQ 0xFFu
static volatile uint8_t retries_req = RETRIES_NO_REQ;

/** 任务私有：命令去重状态、静默窗口结束时刻（系统节拍） */
static nrf_dedup_t dedup;
/** 单独保留最近一次非零点动应答，订阅续租或停车不得使同一次点动重新起动。 */
static nrf_dedup_t last_wheels;
static nrf_cmd_wheels_t last_wheels_request; /**< 和 last_wheels 一起更新，区分重传与序号碰撞。 */
static uint32_t quiet_until;

/**
 * @brief 计算状态包到期 tick：避开上行重试，但静默顺延不超过既有上限。
 * @param scheduled 原定状态包发送时刻（32 位系统毫秒 tick，可回绕）。
 * @return 状态包发送时刻（同一时间基准）；仅由 telemetry 任务调用。
 */
static uint32_t state_due(uint32_t scheduled)
{
    // 比较相对差值，在 32 位 tick 回绕处也维持相同的静默窗口。
    int32_t delay = (int32_t)(quiet_until - scheduled);
    if (delay <= 0)
    {
        return scheduled;
    }
    return scheduled + ((uint32_t)delay < TLM_QUIET_MAX_DEFER_MS ? (uint32_t)delay : TLM_QUIET_MAX_DEFER_MS);
}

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
 * @brief 帧解析器的回调：上行消息统一经 nrf_msg_accept 把关，再按类型应答。
 * @param msg_id  消息编号
 * @param seq     PC 的发送序号（帧层已用它统计丢帧）
 * @param payload 内容
 * @param len     字节数
 * @param ctx     未用
 *
 * 只在本任务里（maix_rx_feed 内）调用；应答直接在这里发出。
 * 带序号的命令先查重：同一序号重发时只把上次的应答再发一遍，不再执行（nrf-link.md §5）。
 */
static void on_frame(uint8_t msg_id, uint8_t seq, const uint8_t *payload, size_t len, void *ctx)
{
    (void)seq;
    (void)ctx;
    nrf_msg_t in;
    nrf_msg_t out;
    uint16_t cmd_seq = 0;
    memset(&out, 0, sizeof out);

    // 唯一入口：比赛模式把关在解包之前（赛题禁止遥控，nrf-link.md §6）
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

    // 带序号的命令：PC 正在等应答、可能重发，静默一段时间不发遥测（应答照发；PING 不触发，免得测往返时间时饿死遥测）
    bool is_cmd = nrf_msg_cmd_seq(&in, &cmd_seq);
    if (is_cmd)
    {
        quiet_until = osKernelGetTickCount() + TLM_QUIET_MS;
    }

    // 诊断与停车共用无线链路；即使中间夹过这些命令，重复点动也不能续期或重新驱动。
    bool moving = msg_id == NRF_MSG_CMD_WHEELS &&
                  (in.u.cmd_wheels.left_permille != 0 || in.u.cmd_wheels.right_permille != 0);
    if (moving && !nrf_dedup_is_new(&last_wheels, cmd_seq))
    {
        if (last_wheels_request.left_permille != in.u.cmd_wheels.left_permille ||
            last_wheels_request.right_permille != in.u.cmd_wheels.right_permille ||
            last_wheels_request.duration_ms != in.u.cmd_wheels.duration_ms)
        {
            // 上位机重启可能复用旧序号；不同内容既不能触发动作，也不能沿用旧的成功确认。
            out.id = NRF_MSG_CMD_ACK;
            out.u.cmd_ack = (nrf_cmd_ack_t){cmd_seq, in.id, NRF_ACK_OUT_OF_RANGE};
            (void)send_msg(&out);
            return;
        }
        st.rx_dup++;
        (void)send_msg(&last_wheels.reply);
        return;
    }

    // 带序号的命令：重复的只重发上次的应答
    bool motion_command = msg_id == NRF_MSG_CMD_WHEELS || msg_id == NRF_MSG_CMD_KEEP;
    if (is_cmd && !motion_command && !nrf_dedup_is_new(&dedup, cmd_seq))
    {
        st.rx_dup++;
        (void)send_msg(&dedup.reply);
        return;
    }

    // 合法的新消息按类型处理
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
            bool known = params_get(in.u.param_get.id, &v);
            out.id = NRF_MSG_PARAM_VALUE;
            out.u.param_value = (nrf_param_value_t){cmd_seq, in.u.param_get.id,
                                                    known ? NRF_PARAM_OK : NRF_PARAM_UNKNOWN,
                                                    known ? v : 0};
            break;
        }
        case NRF_MSG_PARAM_SET:
        {
            // 改内存里的值（范围检查，立即生效）；永久保存要在命令行 `param save`。应答带回改后的当前值
            st.rx_param_set++;
            int32_t v = 0;
            params_result_t r = params_set(in.u.param_set.id, in.u.param_set.value);
            bool known = params_get(in.u.param_set.id, &v);
            out.id = NRF_MSG_PARAM_VALUE;
            out.u.param_value = (nrf_param_value_t){cmd_seq, in.u.param_set.id, (uint8_t)r, known ? v : 0};
            break;
        }
        case NRF_MSG_DIAG_SUB:
            // 订阅只改变调试数据的读取方式；闸门和命令去重均已在前面执行。
            out.id = NRF_MSG_CMD_ACK;
            out.u.cmd_ack = (nrf_cmd_ack_t){cmd_seq, in.id,
                nrf_diag_configure(in.u.diag_sub.mask, in.u.diag_sub.profile, osKernelGetTickCount())
                      ? NRF_ACK_OK : NRF_ACK_OUT_OF_RANGE};
            break;
        case NRF_MSG_CMD_WHEELS:
            // 驱动在同一临界区中检查比赛锁、写两侧 PWM 并启动本机停车定时。
            st.rx_cmd++;
            out.id = NRF_MSG_CMD_ACK;
            out.u.cmd_ack = (nrf_cmd_ack_t){cmd_seq, in.id,
                motor_test_wheels(cmd_seq, in.u.cmd_wheels.left_permille, in.u.cmd_wheels.right_permille,
                                  in.u.cmd_wheels.duration_ms)
                    ? NRF_ACK_OK : NRF_ACK_OUT_OF_RANGE};
            if (moving)
            {
                // 先记下结果再回 ACK，丢应答时同序号也不会产生第二段运动。
                last_wheels_request = in.u.cmd_wheels;
                nrf_dedup_store(&last_wheels, cmd_seq, &out);
            }
            break;
        case NRF_MSG_CMD_KEEP:
            // 心跳只能续当前这段输出的失联期限，不能起动、改变占空比或延长动作总时长。
            out.id = NRF_MSG_CMD_ACK;
            out.u.cmd_ack = (nrf_cmd_ack_t){cmd_seq, in.id,
                motor_test_keep(in.u.cmd_keep.motion_seq, cmd_seq) ? NRF_ACK_OK : NRF_ACK_OUT_OF_RANGE};
            break;
        case NRF_MSG_CMD_DRIVE:
        case NRF_MSG_CMD_SERVO:
        case NRF_MSG_CMD_MODE:
        default:
            // 旧速度、舵机和模式指令仍仅作链路诊断，保持既有工具行为。
            st.rx_cmd++;
            out.id = NRF_MSG_CMD_ACK;
            out.u.cmd_ack = (nrf_cmd_ack_t){cmd_seq, in.id, NRF_ACK_NOT_IMPL};
            break;
    }

    // 命令：记下序号和应答（重复时重发它），计一次执行，发应答
    if (is_cmd)
    {
        st.cmd_exec++;
        if (!motion_command)
        {
            // 点动有独立记录；停车要能随时清除输出，即便序号碰巧与上一条普通命令相同。
            nrf_dedup_store(&dedup, cmd_seq, &out);
        }
        (void)send_msg(&out);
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
    for (;;)
    {
        // 每轮向 safety 任务报到（一轮最长约 50 ms + 一次发送 30 ms）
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
            nrf_dedup_init(&dedup);
            active = true;
            nrf_diag_reset();
            next_tlm = osKernelGetTickCount();
            quiet_until = next_tlm;
        }

        // 改重发次数的请求：只改 SETUP_RETR 一项也要整套重配（nrf24_configure 会先回到待机），配完回到接收
        uint8_t rr = retries_req;
        if (rr != RETRIES_NO_REQ)
        {
            retries_req = RETRIES_NO_REQ;
            link_cfg.retries = rr;
            st.radio_ok = nrf24_configure(&link_cfg) && nrf24_rx_start();
            // 重配失败：交出射频、回到「未激活」，下一轮走正常的重新配置与重试流程
            if (!st.radio_ok)
            {
                nrf24_release();
                active = false;
                continue;
            }
        }

        // 下一次发遥测的时刻：到点且不在静默窗口里（静默期间遥测顺延，不补发）；
        // 顺延最多 TLM_QUIET_MAX_DEFER_MS，PC 连续发命令时遥测也不会断（每 50 + 200 ms 至少一包）
        uint32_t before_wait = osKernelGetTickCount();
        // 过期的截止时间不再保留：无人发送命令数周后，旧 tick 也不会被错当成未来。
        if ((int32_t)(before_wait - quiet_until) >= 0)
        {
            quiet_until = before_wait;
        }
        uint32_t due = state_due(next_tlm);

        // 等 IRQ（收到包）或到发遥测的时刻；超时后也取一次 FIFO，IRQ 漏了也不会丢包
        int32_t wait = (int32_t)(due - before_wait);
        // 比赛固定下行和调试订阅均按短时隙发送；空闲调试仍按状态周期休眠。
        if (!nrf_diag_active(before_wait) && safety_mode() != MODE_MATCH)
        {
            // 即使本轮总是恰好发状态包，也刷新空闲基准，避免 32 位时间半周期歧义。
            next_diag = before_wait;
        }
        else if (wait > (int32_t)DIAG_POLL_MS)
        {
            wait = DIAG_POLL_MS;
        }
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

        // 到点且不在静默窗口里就发一包遥测；落后超过一个周期（静默顺延、吞吐量测试）就从现在重新排，不补发
        uint32_t now = osKernelGetTickCount();
        // drain_rx 可能刚收到新命令；按最新静默窗口重算，但仍保留原有最大顺延。
        due = state_due(next_tlm);
        if ((int32_t)(now - due) >= 0)
        {
            bool state_ok = send_telemetry();
            // 状态包优先；两次发射之间先处理待收上行，尊重刚收到命令的静默窗口。
            if (state_ok)
            {
                drain_rx();
                if ((int32_t)(osKernelGetTickCount() - quiet_until) >= 0)
                {
                    send_heading();
                }
            }
            next_tlm += TLM_PERIOD_MS;
            if ((int32_t)(now - next_tlm) >= 0)
            {
                next_tlm = now + TLM_PERIOD_MS;
            }
        }
        else if ((int32_t)(now - quiet_until) >= 0 && (int32_t)(now - next_diag) >= 0)
        {
            // 每次回到循环先收上行；点阵行低于状态包优先级，拥塞时不补发过时数据。
            nrf_msg_t msg;
            run_mode_t mode = safety_mode();
            bool ready = mode == MODE_MATCH ? nrf_match_next(now, &msg) : nrf_diag_next(now, &msg);
            // 打包中可能发生一键启动；丢掉旧模式选出的包，不让调试订阅越过比赛锁。
            if (ready && safety_mode() == mode)
            {
                bool ok = send_msg(&msg);
                next_diag = osKernelGetTickCount() + (ok ? DIAG_POLL_MS : DIAG_BACKOFF_MS);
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

bool telemetry_set_retries(uint8_t n)
{
    // 比赛模式下不允许改链路参数（命令行已把关，这里兜底）
    if (n > TLM_RETRIES_MAX || safety_mode() != MODE_DEBUG)
    {
        return false;
    }
    retries_req = n;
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
