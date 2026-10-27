/**
 * @file vision_link.c
 * @brief vision_link 任务的实现，接口与职责见 vision_link.h。
 *
 * 单任务循环：从 USART2 流缓冲区取数据（最多等 VLINK_POLL_MS）→ 喂帧解析器 → 处理收到的消息
 * → 检查离线 → 按时间表发送到期的消息。取数据的超时保证发送时间表的分辨率约 1–2 ms。
 * 统计和解析器状态由本任务修改、命令行任务读取，用一把互斥锁保护。
 */
#include "vision_link.h"

#include "cmsis_os.h"
#include "main.h"
#include "maix_msg.h"
#include "time_sync.h"
#include "safety_task.h"
#include "time_us.h"
#include "uart_rx.h"
#include "uart_tx.h"

/** 任务栈：帧缓冲 256 B ×2、payload 247 B、maix_msg_t 约 250 B，加调用链，给 2 KB */
#define VLINK_STACK_BYTES (512u * 4u)
/** 每次从流缓冲区取数据的最长等待（ms）：决定发送时间表的分辨率，POSE 20 ms 一次，2 ms 足够 */
#define VLINK_POLL_MS 2u
/** vlink off 等任务确认停下的上限（ms）：一轮最长 = 读等待 2 ms + 三帧发送约 9 ms，留到 50 ms */
#define VLINK_OFF_WAIT_MS 50u
/** 关闭状态下的轮询间隔（ms） */
#define VLINK_IDLE_MS 50u
/** 每次取数据的块大小（字节） */
#define VLINK_RX_CHUNK 256u
/** 单帧发送超时（ms）：最长帧 256 字节在 921600 下约 2.8 ms，20 ms 足够，超时说明串口卡住 */
#define VLINK_TX_TIMEOUT_MS 20u
/** 发送周期（µs）：HEARTBEAT 10 Hz、TIME_SYNC_REQ 1 Hz、POSE 50 Hz（协议 §3） */
#define VLINK_HEARTBEAT_US 100000u
#define VLINK_SYNC_US      1000000u
#define VLINK_POSE_US      20000u
/** 视觉离线判定：超过 200 ms 没有收到任何帧（协议 §5） */
#define VLINK_OFFLINE_US 200000u
/** HEARTBEAT 的 mode 字段取值（协议 §3：0 调试 / 1 比赛 / 2 结束）；「结束」等策略层实现比赛计时后再发 */
#define VLINK_MODE_DEBUG         0u
#define VLINK_MODE_MATCH         1u
/** HEARTBEAT 的占位值：红方、1 号出发区（选边实现后替换） */
#define VLINK_SIDE_RED           0u
#define VLINK_START_ZONE_DEFAULT 1u

static const osThreadAttr_t vlink_attr = {
    .name = "vision_link",
    .stack_size = VLINK_STACK_BYTES,
    .priority = osPriorityNormal, // §10：vision_link 优先级「中」
};

/**
 * @brief 把运行模式换成 HEARTBEAT 的 mode 字段（协议 §3），视觉端据此知道比赛是否已经开始。
 * @return VLINK_MODE_DEBUG 或 VLINK_MODE_MATCH
 *
 * 逐项映射而不是直接强转枚举：run_mode_t 以后增加取值时，default 分支保守地报「调试」，
 * 不会把一个协议里没有定义的数发给视觉端。只在 vision_link 任务里调用。
 */
static uint8_t heartbeat_mode(void)
{
    switch (safety_mode())
    {
        case MODE_MATCH:
            return VLINK_MODE_MATCH;
        case MODE_DEBUG:
        default:
            return VLINK_MODE_DEBUG;
    }
}
static const osMutexAttr_t vlink_mutex_attr = {
    .name = "vision_link",
    .attr_bits = osMutexPrioInherit,
};

static osMutexId_t vlink_lock;
static volatile bool vlink_enabled = true;
/** 任务确认已经停下、不再读 USART2 时置 true（vision_link_enable(false) 等它，保证单读者） */
static volatile bool vlink_idle;
/** 命令行请求清零统计；由本任务在持锁时执行，避免两边同时改解析器 */
static volatile bool vlink_reset_req;
static vision_link_stats_t st;
static maix_rx_t frx;
static time_sync_t tsync;
/** 被接受样本的 RTT 之和（µs），用于求平均；64 位：1 Hz × 20 ms 上限要几百万年才溢出 */
static uint64_t rtt_sum_us;
static uint8_t tx_seq;
static uint32_t last_rx_us;

/**
 * @brief 把统计和估计器清零（调用方持锁）。
 */
static void reset_locked(void)
{
    bool en = st.enabled;
    st = (vision_link_stats_t){0};
    st.enabled = en;
    maix_rx_init(&frx);
    time_sync_init(&tsync);
    rtt_sum_us = 0;
}

/**
 * @brief 一个好帧的处理（maix_rx_feed 的回调，调用方持锁）。
 * @param id      msg_id
 * @param seq     发送序号（帧层已用于丢帧统计）
 * @param payload 消息内容
 * @param len     payload 字节数
 * @param ctx     指向本批数据被取出时刻的 time_us()（uint32_t），作为 TIME_SYNC_RESP 的接收时刻
 */
static void on_frame(uint8_t id, uint8_t seq, const uint8_t *payload, size_t len, void *ctx)
{
    (void)seq;
    uint32_t t_rx = *(const uint32_t *)ctx;
    static maix_msg_t msg; // 约 250 字节，放静态区；只有本任务调用
    maix_msg_result_t r = maix_msg_unpack(id, payload, len, &msg);
    if (r == MAIX_UNPACK_UNKNOWN)
    {
        st.unknown_ids++;
        return;
    }
    if (r == MAIX_UNPACK_LEN_MISMATCH)
    {
        st.len_mismatch++;
        return;
    }
    // 按类型计数：0x81..0x86 对应 rx_by_type[0..5]；STM32 发出的类型（0x01..0x03）出现在这里属于异常，记为未知
    if (id >= MAIX_MSG_STATUS && id <= MAIX_MSG_CLAW_CHECK)
    {
        st.rx_by_type[id - MAIX_MSG_STATUS]++;
    }
    else
    {
        st.unknown_ids++;
        return;
    }
    // 时间同步：请求时刻 = 应答里原样返回的 mcu_us，接收时刻 = 本批数据取出的时刻
    if (id == MAIX_MSG_TIME_SYNC_RESP)
    {
        const maix_time_sync_resp_t *resp = &msg.u.time_sync_resp;
        bool ok = time_sync_add(&tsync, resp->mcu_us, resp->cam_us, t_rx);
        st.rtt_last_us = tsync.last_rtt_us;
        if (ok)
        {
            uint32_t rtt = tsync.last_rtt_us;
            rtt_sum_us += rtt;
            st.rtt_min_us = (tsync.accepted == 1u || rtt < st.rtt_min_us) ? rtt : st.rtt_min_us;
            st.rtt_max_us = (rtt > st.rtt_max_us) ? rtt : st.rtt_max_us;
            st.rtt_avg_us = (uint32_t)(rtt_sum_us / tsync.accepted);
        }
        st.sync_accepted = tsync.accepted;
        st.sync_rejected = tsync.rejected;
        st.offset_valid = time_sync_offset(&tsync, &st.offset_us);
    }
}

/**
 * @brief 打包一条消息成帧并发出。
 * @param msg 消息（id 和内容已填好）
 *
 * 只在本任务里调用；阻塞到发完（最长约 3 ms）。
 */
static void send_msg(const maix_msg_t *msg)
{
    static uint8_t payload[MAIX_MAX_PAYLOAD];
    static uint8_t frame[MAIX_MAX_FRAME];
    size_t plen = maix_msg_pack(msg, payload, sizeof payload);
    size_t n = maix_frame_encode((uint8_t)msg->id, tx_seq, payload, plen, frame, sizeof frame);
    // 序号每发一帧加 1（协议 v0.2 约定 4：一个发送方一个计数器，所有消息共用），发送失败也算用掉一个号，
    // 这样对方能从跳号看出这次失败
    tx_seq++;
    bool ok = (n > 0u) && uart_tx_send(UART_PORT_2, frame, n, VLINK_TX_TIMEOUT_MS);
    osMutexAcquire(vlink_lock, osWaitForever);
    if (ok)
    {
        st.tx_frames++;
    }
    else
    {
        st.tx_fail++;
    }
    osMutexRelease(vlink_lock);
}

/**
 * @brief 判断一个周期性发送是否到期，到期就把下次时刻推后一个周期。
 * @param now     当前时刻 µs
 * @param next    下次发送时刻 µs（原地更新）
 * @param period  周期 µs
 * @return 到期返回 true
 *
 * 用「下次时刻 += 周期」而不是「= now + 周期」，平均频率不会因处理延迟而变慢；
 * 落后超过一个周期（例如链路刚打开）就直接从现在重新开始，不补发。
 */
static bool due(uint32_t now, uint32_t *next, uint32_t period)
{
    if ((int32_t)(now - *next) < 0)
    {
        return false;
    }
    *next += period;
    if ((int32_t)(now - *next) >= 0)
    {
        *next = now + period;
    }
    return true;
}

/**
 * @brief vision_link 任务入口。
 * @param argument 未使用
 *
 * 永不返回。见文件头。
 */
static void vision_link_task(void *argument)
{
    (void)argument;
    static uint8_t chunk[VLINK_RX_CHUNK];
    bool rx_ok = uart_rx_start(UART_PORT_2);
    uint32_t now = time_us();
    uint32_t next_hb = now;
    uint32_t next_sync = now;
    uint32_t next_pose = now;
    bool was_enabled = false;
    last_rx_us = now;

    for (;;)
    {
        // 每轮向 safety 任务报到（打开时一轮 ≤ 10 ms，关闭时 VLINK_IDLE_MS）
        safety_wdg_checkin(WDG_TASK_VISION);

        // 关闭（或接收没启动成功）时不碰 USART2，把它让给台架测试
        if (!vlink_enabled || !rx_ok)
        {
            was_enabled = false;
            vlink_idle = true;
            osDelay(VLINK_IDLE_MS);
            continue;
        }
        vlink_idle = false;
        // 刚打开：丢掉关闭期间积存的数据和半帧残留，从干净状态开始
        if (!was_enabled)
        {
            while (uart_rx_read(UART_PORT_2, chunk, sizeof chunk, 0) > 0)
            {
            }
            osMutexAcquire(vlink_lock, osWaitForever);
            maix_rx_init(&frx);
            osMutexRelease(vlink_lock);
            was_enabled = true;
            last_rx_us = time_us();
        }

        // 第 1 步：取数据并解析；本批的取出时刻作为其中 TIME_SYNC_RESP 的接收时刻。
        // 已知误差：应答若在本任务阻塞发送（send_msg，每帧 ≤ 3 ms）期间到达，要等发完才被取出，
        // RTT 会偏大、偏移估计偏差最多为这段等待的一半；超过 20 ms 的样本会被直接丢弃
        size_t n = uart_rx_read(UART_PORT_2, chunk, sizeof chunk, VLINK_POLL_MS);
        uint32_t t_rx = time_us();
        osMutexAcquire(vlink_lock, osWaitForever);
        if (vlink_reset_req)
        {
            reset_locked();
            vlink_reset_req = false;
        }
        if (n > 0u)
        {
            uint32_t good_before = frx.stats.good_frames;
            maix_rx_feed(&frx, chunk, n, on_frame, &t_rx);
            st.frame = frx.stats;
            // 收到任何好帧（不论类型）都算链路在线
            if (frx.stats.good_frames != good_before)
            {
                last_rx_us = t_rx;
                st.online = true;
            }
        }
        // 第 2 步：离线判定（协议 §5：200 ms 没收到任何帧）
        if (st.online && (time_us() - last_rx_us) > VLINK_OFFLINE_US)
        {
            st.online = false;
            st.offline_events++;
        }
        osMutexRelease(vlink_lock);

        // 第 3 步：发送到期的消息（发送阻塞期间不持锁，命令行查询不会被卡住）
        now = time_us();
        static maix_msg_t out;
        if (due(now, &next_sync, VLINK_SYNC_US))
        {
            out.id = MAIX_MSG_TIME_SYNC_REQ;
            out.u.time_sync_req.mcu_us = time_us(); // 尽量贴近真正发出的时刻
            send_msg(&out);
        }
        if (due(now, &next_hb, VLINK_HEARTBEAT_US))
        {
            out.id = MAIX_MSG_HEARTBEAT;
            out.u.heartbeat = (maix_heartbeat_t){time_us(), heartbeat_mode(), VLINK_SIDE_RED,
                                                 VLINK_START_ZONE_DEFAULT};
            send_msg(&out);
        }
        if (due(now, &next_pose, VLINK_POSE_US))
        {
            out.id = MAIX_MSG_POSE;
            out.u.pose = (maix_pose_t){time_us(), 0, 0, 0};
            send_msg(&out);
        }
    }
}

void vision_link_start(void)
{
    vlink_lock = osMutexNew(&vlink_mutex_attr);
    maix_rx_init(&frx);
    time_sync_init(&tsync);
    st.enabled = true;
    if (vlink_lock == NULL || osThreadNew(vision_link_task, NULL, &vlink_attr) == NULL)
    {
        Error_Handler();
    }
}

void vision_link_enable(bool on)
{
    osMutexAcquire(vlink_lock, osWaitForever);
    // 比赛模式下不允许关闭链路：命令行把关之后才切换到比赛模式的竞争情况在这里兜底
    if (!on && safety_mode() == MODE_MATCH)
    {
        osMutexRelease(vlink_lock);
        return;
    }
    if (!on)
    {
        vlink_idle = false; // 由任务在进入关闭分支时重新置 true
    }
    vlink_enabled = on;
    st.enabled = on;
    if (!on)
    {
        st.online = false;
    }
    osMutexRelease(vlink_lock);
    // 关闭：等任务确认停下（它最多在 uart_rx_read 里再等 VLINK_POLL_MS，或正在发一帧），
    // 返回之后调用方（例如 uart loop 2）就能安全地成为 USART2 的唯一读者
    if (!on)
    {
        for (uint32_t waited = 0; !vlink_idle && waited < VLINK_OFF_WAIT_MS; waited++)
        {
            osDelay(1);
        }
    }
}

bool vision_link_is_enabled(void)
{
    return vlink_enabled;
}

void vision_link_get_stats(vision_link_stats_t *out)
{
    osMutexAcquire(vlink_lock, osWaitForever);
    *out = st;
    osMutexRelease(vlink_lock);
}

void vision_link_reset_stats(void)
{
    // 由本任务在下一轮循环里持锁执行；链路关闭时任务不跑循环，直接在这里做
    osMutexAcquire(vlink_lock, osWaitForever);
    if (vlink_enabled)
    {
        vlink_reset_req = true;
    }
    else
    {
        reset_locked();
    }
    osMutexRelease(vlink_lock);
}
