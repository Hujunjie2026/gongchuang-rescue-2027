/**
 * @file nrf_msg.c
 * @brief nRF 链路应用层的实现：消息打包解包、无线包长度字节、上行把关。接口说明和依据见 nrf_msg.h。
 *
 * 纯 C，不依赖 HAL；行为规格见 tests/test_nrf_msg.c。所有多字节字段小端（nrf-link.md §3）。
 */
#include "nrf_msg.h"

#include <string.h>

/** TEST_BURST 在 idx、mcu_us 之后补 0 的字节数：22 − 4 − 4 = 14，凑满一包 */
#define BURST_PAD 14u

/**
 * @brief 各消息 payload 的定义长度（nrf-link.md §3）。
 * @param id 消息编号
 * @return 字节数；本批未定义的编号（含 TLM_POSE、TLM_SENSORS）返回 0
 *
 * 纯函数，可重入。
 */
static size_t msg_len(uint8_t id)
{
    switch (id)
    {
        case NRF_MSG_TLM_STATE:
            return 22u; // u32 t_ms, u8 mode, u32 match_ms, u8 flags, u16 ×6
        case NRF_MSG_PARAM_VALUE:
            return 9u; // u16 seq, u16 id, u8 status, i32 value
        case NRF_MSG_CMD_ACK:
            return 4u; // u16 seq, u8 msg_id, u8 status
        case NRF_MSG_PARAM_GET:
            return 4u; // u16 seq, u16 id
        case NRF_MSG_CMD_DRIVE:
            return 6u; // u16 seq, i16 left, i16 right
        case NRF_MSG_CMD_SERVO:
            return 4u; // u16 seq, i16 angle_cdeg
        case NRF_MSG_CMD_MODE:
            return 3u; // u16 seq, u8 test_mode
        case NRF_MSG_PARAM_SET:
            return 8u; // u16 seq, u16 id, i32 value
        case NRF_MSG_PING:
            return 6u; // u16 seq, u32 pc_us
        case NRF_MSG_PONG:
            return 10u; // u16 seq, u32 pc_us, u32 mcu_us
        case NRF_MSG_TEST_BURST:
            return NRF_MSG_MAX_PAYLOAD; // u32 idx, u32 mcu_us, 14 × 0
        default:
            return 0u;
    }
}

/**
 * @brief 写小端 u16。
 * @param p 输出位置（2 字节）
 * @param v 值
 */
static void put_u16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)v;        // 低字节在前
    p[1] = (uint8_t)(v >> 8); // 高字节
}

/**
 * @brief 写小端 u32。
 * @param p 输出位置（4 字节）
 * @param v 值
 */
static void put_u32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)v;         // bit 7:0
    p[1] = (uint8_t)(v >> 8);  // bit 15:8
    p[2] = (uint8_t)(v >> 16); // bit 23:16
    p[3] = (uint8_t)(v >> 24); // bit 31:24
}

/**
 * @brief 读小端 u16。
 * @param p 输入（2 字节）
 * @return 值
 */
static uint16_t get_u16(const uint8_t *p)
{
    return (uint16_t)(p[0] | (p[1] << 8));
}

/**
 * @brief 读小端 u32。
 * @param p 输入（4 字节）
 * @return 值
 */
static uint32_t get_u32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) |
           ((uint32_t)p[3] << 24);
}

size_t nrf_msg_pack(const nrf_msg_t *m, uint8_t *out, size_t cap)
{
    size_t n = msg_len(m->id);
    if (n == 0u || n > cap)
    {
        return 0u;
    }
    // 按字段表顺序逐个写入（偏移见各分支注释）
    switch (m->id)
    {
        case NRF_MSG_TLM_STATE:
        {
            const nrf_tlm_state_t *s = &m->u.tlm_state;
            put_u32(&out[0], s->t_ms);      // 0..3
            out[4] = s->mode;               // 4
            put_u32(&out[5], s->match_ms);  // 5..8
            out[9] = s->flags;              // 9
            put_u16(&out[10], s->rx_frames); // 10..11
            put_u16(&out[12], s->rx_denied); // 12..13
            put_u16(&out[14], s->tx_fail);  // 14..15
            put_u16(&out[16], s->vbat_mv);  // 16..17
            put_u16(&out[18], s->v5_mv);    // 18..19
            put_u16(&out[20], s->cmd_exec); // 20..21
            break;
        }
        case NRF_MSG_PARAM_VALUE:
            put_u16(&out[0], m->u.param_value.seq);
            put_u16(&out[2], m->u.param_value.id);
            out[4] = m->u.param_value.status;
            put_u32(&out[5], (uint32_t)m->u.param_value.value); // 有符号按补码原样写
            break;
        case NRF_MSG_CMD_ACK:
            put_u16(&out[0], m->u.cmd_ack.seq);
            out[2] = m->u.cmd_ack.msg_id;
            out[3] = m->u.cmd_ack.status;
            break;
        case NRF_MSG_PARAM_GET:
            put_u16(&out[0], m->u.param_get.seq);
            put_u16(&out[2], m->u.param_get.id);
            break;
        case NRF_MSG_CMD_DRIVE:
            put_u16(&out[0], m->u.cmd_drive.seq);
            put_u16(&out[2], (uint16_t)m->u.cmd_drive.left_mm_s);
            put_u16(&out[4], (uint16_t)m->u.cmd_drive.right_mm_s);
            break;
        case NRF_MSG_CMD_SERVO:
            put_u16(&out[0], m->u.cmd_servo.seq);
            put_u16(&out[2], (uint16_t)m->u.cmd_servo.angle_cdeg);
            break;
        case NRF_MSG_CMD_MODE:
            put_u16(&out[0], m->u.cmd_mode.seq);
            out[2] = m->u.cmd_mode.test_mode;
            break;
        case NRF_MSG_PARAM_SET:
            put_u16(&out[0], m->u.param_set.seq);
            put_u16(&out[2], m->u.param_set.id);
            put_u32(&out[4], (uint32_t)m->u.param_set.value);
            break;
        case NRF_MSG_PING:
            put_u16(&out[0], m->u.ping.seq);
            put_u32(&out[2], m->u.ping.pc_us);
            break;
        case NRF_MSG_PONG:
            put_u16(&out[0], m->u.pong.seq);
            put_u32(&out[2], m->u.pong.pc_us);
            put_u32(&out[6], m->u.pong.mcu_us);
            break;
        case NRF_MSG_TEST_BURST:
        default:
            put_u32(&out[0], m->u.test_burst.idx);
            put_u32(&out[4], m->u.test_burst.mcu_us);
            memset(&out[8], 0, BURST_PAD);
            break;
    }
    return n;
}

bool nrf_msg_unpack(uint8_t id, const uint8_t *p, size_t n, nrf_msg_t *out)
{
    size_t want = msg_len(id);
    // 长度必须正好等于定义：多一个少一个都说明两边版本不一致或数据坏了
    if (want == 0u || n != want)
    {
        return false;
    }
    memset(out, 0, sizeof *out);
    out->id = id;
    switch (id)
    {
        case NRF_MSG_TLM_STATE:
        {
            nrf_tlm_state_t *s = &out->u.tlm_state;
            s->t_ms = get_u32(&p[0]);
            s->mode = p[4];
            s->match_ms = get_u32(&p[5]);
            s->flags = p[9];
            s->rx_frames = get_u16(&p[10]);
            s->rx_denied = get_u16(&p[12]);
            s->tx_fail = get_u16(&p[14]);
            s->vbat_mv = get_u16(&p[16]);
            s->v5_mv = get_u16(&p[18]);
            s->cmd_exec = get_u16(&p[20]);
            break;
        }
        case NRF_MSG_PARAM_VALUE:
            out->u.param_value.seq = get_u16(&p[0]);
            out->u.param_value.id = get_u16(&p[2]);
            out->u.param_value.status = p[4];
            out->u.param_value.value = (int32_t)get_u32(&p[5]);
            break;
        case NRF_MSG_CMD_ACK:
            out->u.cmd_ack.seq = get_u16(&p[0]);
            out->u.cmd_ack.msg_id = p[2];
            out->u.cmd_ack.status = p[3];
            break;
        case NRF_MSG_PARAM_GET:
            out->u.param_get.seq = get_u16(&p[0]);
            out->u.param_get.id = get_u16(&p[2]);
            break;
        case NRF_MSG_CMD_DRIVE:
            out->u.cmd_drive.seq = get_u16(&p[0]);
            out->u.cmd_drive.left_mm_s = (int16_t)get_u16(&p[2]);
            out->u.cmd_drive.right_mm_s = (int16_t)get_u16(&p[4]);
            break;
        case NRF_MSG_CMD_SERVO:
            out->u.cmd_servo.seq = get_u16(&p[0]);
            out->u.cmd_servo.angle_cdeg = (int16_t)get_u16(&p[2]);
            break;
        case NRF_MSG_CMD_MODE:
            out->u.cmd_mode.seq = get_u16(&p[0]);
            out->u.cmd_mode.test_mode = p[2];
            break;
        case NRF_MSG_PARAM_SET:
            out->u.param_set.seq = get_u16(&p[0]);
            out->u.param_set.id = get_u16(&p[2]);
            out->u.param_set.value = (int32_t)get_u32(&p[4]);
            break;
        case NRF_MSG_PING:
            out->u.ping.seq = get_u16(&p[0]);
            out->u.ping.pc_us = get_u32(&p[2]);
            break;
        case NRF_MSG_PONG:
            out->u.pong.seq = get_u16(&p[0]);
            out->u.pong.pc_us = get_u32(&p[2]);
            out->u.pong.mcu_us = get_u32(&p[6]);
            break;
        case NRF_MSG_TEST_BURST:
        default:
            out->u.test_burst.idx = get_u32(&p[0]);
            out->u.test_burst.mcu_us = get_u32(&p[4]);
            break;
    }
    return true;
}

nrf_rx_verdict_t nrf_msg_accept(run_mode_t mode, uint8_t id, const uint8_t *p, size_t n,
                                nrf_msg_t *out)
{
    // 第 1 步：比赛模式把关，在解包之前（赛题禁止遥控；格式对不对都不看）
    if (!match_gate_nrf(mode, id))
    {
        return NRF_RX_DENIED;
    }
    // 第 2 步：只认 PC→车方向的编号；车→PC 的编号从 PC 发来就是异常
    switch (id)
    {
        case NRF_MSG_PING:
        case NRF_MSG_PARAM_GET:
        case NRF_MSG_PARAM_SET:
        case NRF_MSG_CMD_DRIVE:
        case NRF_MSG_CMD_SERVO:
        case NRF_MSG_CMD_MODE:
            break;
        default:
            return NRF_RX_UNKNOWN;
    }
    // 第 3 步：长度必须正好符合定义
    return nrf_msg_unpack(id, p, n, out) ? NRF_RX_OK : NRF_RX_BAD_LEN;
}

bool nrf_msg_cmd_seq(const nrf_msg_t *m, uint16_t *seq)
{
    // 每种命令的序号都在 payload 最前面，但在结构体里是不同的成员，逐个取
    switch (m->id)
    {
        case NRF_MSG_PARAM_GET:
            *seq = m->u.param_get.seq;
            return true;
        case NRF_MSG_PARAM_SET:
            *seq = m->u.param_set.seq;
            return true;
        case NRF_MSG_CMD_DRIVE:
            *seq = m->u.cmd_drive.seq;
            return true;
        case NRF_MSG_CMD_SERVO:
            *seq = m->u.cmd_servo.seq;
            return true;
        case NRF_MSG_CMD_MODE:
            *seq = m->u.cmd_mode.seq;
            return true;
        default:
            return false;
    }
}

void nrf_dedup_init(nrf_dedup_t *d)
{
    memset(d, 0, sizeof *d);
}

bool nrf_dedup_is_new(const nrf_dedup_t *d, uint16_t seq)
{
    // 还没收到过命令时一切都是新的；之后只有和上一条序号相同才算重复（PC 停等式发送，窗口 1）
    return !d->valid || seq != d->seq;
}

void nrf_dedup_store(nrf_dedup_t *d, uint16_t seq, const nrf_msg_t *reply)
{
    d->valid = true;
    d->seq = seq;
    d->reply = *reply;
}

size_t nrf_pkt_build(const uint8_t *data, size_t n, uint8_t pkt[NRF_PKT_LEN])
{
    if (n == 0u || n > NRF_PKT_DATA_MAX)
    {
        return 0u;
    }
    // 第 0 字节 = 有效数据长度，随后是数据，剩余补 0（收发器只转发前 n 字节，nrf-link.md §2）
    pkt[0] = (uint8_t)n;
    memcpy(&pkt[1], data, n);
    memset(&pkt[1 + n], 0, NRF_PKT_DATA_MAX - n);
    return NRF_PKT_LEN;
}

size_t nrf_pkt_data(const uint8_t pkt[NRF_PKT_LEN], const uint8_t **data)
{
    // 长度字节只能是 1..31；其他值说明不是收发器格式的包（或包坏了）
    uint8_t n = pkt[0];
    if (n == 0u || n > NRF_PKT_DATA_MAX)
    {
        return 0u;
    }
    *data = &pkt[1];
    return n;
}
