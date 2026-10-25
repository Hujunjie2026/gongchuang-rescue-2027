/**
 * @file maix_msg.c
 * @brief MaixCAM2 链路消息层的实现，接口见 maix_msg.h，行为规格见 tests/test_maix_msg.c。
 *
 * 写法：一个「游标」结构体顺序读写小端字段，每条消息的打包和解包都严格按协议 §3 表格的字段顺序，
 * 一行对应表里的一个字段，便于逐行对照协议核查。
 */
#include "maix_msg.h"

/** 各定长消息的 payload 字节数（协议 v0.2 §3「共 N 字节」） */
#define LEN_HEARTBEAT      7u
#define LEN_TIME_SYNC_REQ  4u
#define LEN_POSE           10u
#define LEN_STATUS         6u
#define LEN_TIME_SYNC_RESP 8u
#define LEN_OPPONENT       16u
#define LEN_CLAW_CHECK     12u
/** TARGETS、LANDMARKS 的固定头（cam_us 4 + n 1）与每个条目的字节数 */
#define LEN_LIST_HEAD 5u
#define LEN_LIST_ITEM 8u

/** 顺序写游标：越界后 ok 置 false，之后的写入都被忽略 */
typedef struct
{
    uint8_t *p;  /**< 缓冲区 */
    size_t cap;  /**< 容量 */
    size_t n;    /**< 已写字节数 */
    bool ok;     /**< 是否一直没有越界 */
} wcur_t;

/** 顺序读游标：越界后 ok 置 false，之后读到的都是 0 */
typedef struct
{
    const uint8_t *p; /**< payload */
    size_t len;       /**< payload 长度 */
    size_t n;         /**< 已读字节数 */
    bool ok;          /**< 是否一直没有越界 */
} rcur_t;

/**
 * @brief 写 1 字节。
 * @param w 游标
 * @param v 值
 */
static void put_u8(wcur_t *w, uint8_t v)
{
    if (w->n + 1u > w->cap)
    {
        w->ok = false;
        return;
    }
    w->p[w->n++] = v;
}

/**
 * @brief 写 16 位小端（低字节在前）。
 * @param w 游标
 * @param v 值（有符号字段按补码位模式传入）
 */
static void put_u16(wcur_t *w, uint16_t v)
{
    put_u8(w, (uint8_t)(v & 0xFFu));
    put_u8(w, (uint8_t)(v >> 8));
}

/**
 * @brief 写 32 位小端。
 * @param w 游标
 * @param v 值
 */
static void put_u32(wcur_t *w, uint32_t v)
{
    put_u16(w, (uint16_t)(v & 0xFFFFu));
    put_u16(w, (uint16_t)(v >> 16));
}

/**
 * @brief 读 1 字节。
 * @param r 游标
 * @return 值；越界时返回 0 并把 r->ok 置 false
 */
static uint8_t get_u8(rcur_t *r)
{
    if (r->n + 1u > r->len)
    {
        r->ok = false;
        return 0;
    }
    return r->p[r->n++];
}

/**
 * @brief 读 16 位小端。
 * @param r 游标
 * @return 值
 */
static uint16_t get_u16(rcur_t *r)
{
    uint16_t lo = get_u8(r);
    uint16_t hi = get_u8(r);
    return (uint16_t)(lo | (uint16_t)(hi << 8));
}

/**
 * @brief 读 32 位小端。
 * @param r 游标
 * @return 值
 */
static uint32_t get_u32(rcur_t *r)
{
    uint32_t lo = get_u16(r);
    uint32_t hi = get_u16(r);
    return lo | (hi << 16);
}

/**
 * @brief 读 16 位小端并按补码解释为有符号数。
 * @param r 游标
 * @return 值
 *
 * 用 int32 减 65536 而不是直接强转 int16_t：超范围的无符号转有符号是实现定义行为。
 */
static int16_t get_i16(rcur_t *r)
{
    uint16_t u = get_u16(r);
    return (int16_t)((u >= 0x8000u) ? (int32_t)u - 0x10000 : (int32_t)u);
}

size_t maix_msg_pack(const maix_msg_t *msg, uint8_t *out, size_t cap)
{
    wcur_t w = {out, cap, 0, true};
    // 每个分支一行一个字段，顺序与协议 §3 表格一致
    switch (msg->id)
    {
        case MAIX_MSG_HEARTBEAT:
            put_u32(&w, msg->u.heartbeat.mcu_us);
            put_u8(&w, msg->u.heartbeat.mode);
            put_u8(&w, msg->u.heartbeat.side);
            put_u8(&w, msg->u.heartbeat.start_zone);
            break;
        case MAIX_MSG_TIME_SYNC_REQ:
            put_u32(&w, msg->u.time_sync_req.mcu_us);
            break;
        case MAIX_MSG_POSE:
            put_u32(&w, msg->u.pose.mcu_us);
            put_u16(&w, (uint16_t)msg->u.pose.x);
            put_u16(&w, (uint16_t)msg->u.pose.y);
            put_u16(&w, (uint16_t)msg->u.pose.theta);
            break;
        case MAIX_MSG_STATUS:
            put_u8(&w, msg->u.status.cam_main_ok);
            put_u8(&w, msg->u.status.cam_front_ok);
            put_u8(&w, msg->u.status.fps_main);
            put_u8(&w, msg->u.status.fps_front);
            put_u16(&w, msg->u.status.err_flags);
            break;
        case MAIX_MSG_TIME_SYNC_RESP:
            put_u32(&w, msg->u.time_sync_resp.mcu_us);
            put_u32(&w, msg->u.time_sync_resp.cam_us);
            break;
        case MAIX_MSG_TARGETS:
            // n 超过 30 会让整帧超过 256 字节（v0.2 约定 2），拒绝打包
            if (msg->u.targets.n > MAIX_MAX_ITEMS)
            {
                return 0;
            }
            put_u32(&w, msg->u.targets.cam_us);
            put_u8(&w, msg->u.targets.n);
            for (unsigned i = 0; i < msg->u.targets.n; i++)
            {
                const maix_target_t *t = &msg->u.targets.items[i];
                put_u8(&w, t->cls);
                put_u8(&w, t->track_id);
                put_u16(&w, (uint16_t)t->x);
                put_u16(&w, (uint16_t)t->y);
                put_u8(&w, t->conf);
                put_u8(&w, t->flags);
            }
            break;
        case MAIX_MSG_OPPONENT:
            put_u32(&w, msg->u.opponent.cam_us);
            put_u8(&w, msg->u.opponent.valid);
            put_u16(&w, (uint16_t)msg->u.opponent.x);
            put_u16(&w, (uint16_t)msg->u.opponent.y);
            put_u16(&w, (uint16_t)msg->u.opponent.vx);
            put_u16(&w, (uint16_t)msg->u.opponent.vy);
            put_u16(&w, (uint16_t)msg->u.opponent.heading);
            put_u8(&w, msg->u.opponent.conf);
            break;
        case MAIX_MSG_LANDMARKS:
            if (msg->u.landmarks.n > MAIX_MAX_ITEMS)
            {
                return 0;
            }
            put_u32(&w, msg->u.landmarks.cam_us);
            put_u8(&w, msg->u.landmarks.n);
            for (unsigned i = 0; i < msg->u.landmarks.n; i++)
            {
                const maix_landmark_t *l = &msg->u.landmarks.items[i];
                put_u8(&w, l->type);
                put_u16(&w, (uint16_t)l->x);
                put_u16(&w, (uint16_t)l->y);
                put_u16(&w, (uint16_t)l->angle);
                put_u8(&w, l->conf);
            }
            break;
        case MAIX_MSG_CLAW_CHECK:
            put_u32(&w, msg->u.claw_check.cam_us);
            put_u8(&w, msg->u.claw_check.n_supply);
            put_u8(&w, msg->u.claw_check.n_core);
            put_u8(&w, msg->u.claw_check.n_casualty);
            put_u8(&w, msg->u.claw_check.n_danger);
            put_u8(&w, msg->u.claw_check.n_unknown);
            put_u8(&w, msg->u.claw_check.ahead);
            put_u16(&w, (uint16_t)msg->u.claw_check.ahead_dist);
            break;
        default:
            // CONFIG 等本阶段未实现的消息不打包
            return 0;
    }
    return w.ok ? w.n : 0u;
}

maix_msg_result_t maix_msg_unpack(uint8_t id, const uint8_t *payload, size_t len, maix_msg_t *out)
{
    rcur_t r = {payload, len, 0, true};
    out->id = (maix_msg_id_t)id;
    // 先按 msg_id 检查长度（v0.2 约定 6），再逐字段读；顺序与协议 §3 表格一致
    switch (id)
    {
        case MAIX_MSG_HEARTBEAT:
            if (len != LEN_HEARTBEAT)
            {
                return MAIX_UNPACK_LEN_MISMATCH;
            }
            out->u.heartbeat.mcu_us = get_u32(&r);
            out->u.heartbeat.mode = get_u8(&r);
            out->u.heartbeat.side = get_u8(&r);
            out->u.heartbeat.start_zone = get_u8(&r);
            break;
        case MAIX_MSG_TIME_SYNC_REQ:
            if (len != LEN_TIME_SYNC_REQ)
            {
                return MAIX_UNPACK_LEN_MISMATCH;
            }
            out->u.time_sync_req.mcu_us = get_u32(&r);
            break;
        case MAIX_MSG_POSE:
            if (len != LEN_POSE)
            {
                return MAIX_UNPACK_LEN_MISMATCH;
            }
            out->u.pose.mcu_us = get_u32(&r);
            out->u.pose.x = get_i16(&r);
            out->u.pose.y = get_i16(&r);
            out->u.pose.theta = get_i16(&r);
            break;
        case MAIX_MSG_STATUS:
            if (len != LEN_STATUS)
            {
                return MAIX_UNPACK_LEN_MISMATCH;
            }
            out->u.status.cam_main_ok = get_u8(&r);
            out->u.status.cam_front_ok = get_u8(&r);
            out->u.status.fps_main = get_u8(&r);
            out->u.status.fps_front = get_u8(&r);
            out->u.status.err_flags = get_u16(&r);
            break;
        case MAIX_MSG_TIME_SYNC_RESP:
            if (len != LEN_TIME_SYNC_RESP)
            {
                return MAIX_UNPACK_LEN_MISMATCH;
            }
            out->u.time_sync_resp.mcu_us = get_u32(&r);
            out->u.time_sync_resp.cam_us = get_u32(&r);
            break;
        case MAIX_MSG_TARGETS:
        {
            // 变长：先要有固定头；n 不超过 30，且 len 必须正好等于 5 + 8n
            if (len < LEN_LIST_HEAD)
            {
                return MAIX_UNPACK_LEN_MISMATCH;
            }
            out->u.targets.cam_us = get_u32(&r);
            uint8_t n = get_u8(&r);
            if (n > MAIX_MAX_ITEMS || len != LEN_LIST_HEAD + LEN_LIST_ITEM * (size_t)n)
            {
                return MAIX_UNPACK_LEN_MISMATCH;
            }
            out->u.targets.n = n;
            for (unsigned i = 0; i < n; i++)
            {
                maix_target_t *t = &out->u.targets.items[i];
                t->cls = get_u8(&r);
                t->track_id = get_u8(&r);
                t->x = get_i16(&r);
                t->y = get_i16(&r);
                t->conf = get_u8(&r);
                t->flags = get_u8(&r);
            }
            break;
        }
        case MAIX_MSG_OPPONENT:
            if (len != LEN_OPPONENT)
            {
                return MAIX_UNPACK_LEN_MISMATCH;
            }
            out->u.opponent.cam_us = get_u32(&r);
            out->u.opponent.valid = get_u8(&r);
            out->u.opponent.x = get_i16(&r);
            out->u.opponent.y = get_i16(&r);
            out->u.opponent.vx = get_i16(&r);
            out->u.opponent.vy = get_i16(&r);
            out->u.opponent.heading = get_i16(&r);
            out->u.opponent.conf = get_u8(&r);
            break;
        case MAIX_MSG_LANDMARKS:
        {
            if (len < LEN_LIST_HEAD)
            {
                return MAIX_UNPACK_LEN_MISMATCH;
            }
            out->u.landmarks.cam_us = get_u32(&r);
            uint8_t n = get_u8(&r);
            if (n > MAIX_MAX_ITEMS || len != LEN_LIST_HEAD + LEN_LIST_ITEM * (size_t)n)
            {
                return MAIX_UNPACK_LEN_MISMATCH;
            }
            out->u.landmarks.n = n;
            for (unsigned i = 0; i < n; i++)
            {
                maix_landmark_t *l = &out->u.landmarks.items[i];
                l->type = get_u8(&r);
                l->x = get_i16(&r);
                l->y = get_i16(&r);
                l->angle = get_i16(&r);
                l->conf = get_u8(&r);
            }
            break;
        }
        case MAIX_MSG_CLAW_CHECK:
            if (len != LEN_CLAW_CHECK)
            {
                return MAIX_UNPACK_LEN_MISMATCH;
            }
            out->u.claw_check.cam_us = get_u32(&r);
            out->u.claw_check.n_supply = get_u8(&r);
            out->u.claw_check.n_core = get_u8(&r);
            out->u.claw_check.n_casualty = get_u8(&r);
            out->u.claw_check.n_danger = get_u8(&r);
            out->u.claw_check.n_unknown = get_u8(&r);
            out->u.claw_check.ahead = get_u8(&r);
            out->u.claw_check.ahead_dist = get_i16(&r);
            break;
        default:
            // 不认识的 msg_id，以及本阶段未实现的 CONFIG（v0.2 约定 5）
            return MAIX_UNPACK_UNKNOWN;
    }
    // 长度已先行检查，正常不会越界；保留这一判断作防御
    return r.ok ? MAIX_UNPACK_OK : MAIX_UNPACK_LEN_MISMATCH;
}
