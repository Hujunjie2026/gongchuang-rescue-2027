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
        case NRF_MSG_ROUTE_REQUEST:
        case NRF_MSG_ROUTE_REPLY:
            return NRF_ROUTE_LEN; /* §3.2 两个方向都占满一包。 */
        case NRF_MSG_DIAG_SUB:
            return 4u; // 订阅命令：序号、流掩码、档位
        case NRF_MSG_DIAG_IMU:
            return 22u; // 六轴样本：时标 µs、加速度 mg、角速度 mdps
        case NRF_MSG_DIAG_TOF_ROW:
            return 21u; // 同次采集的一行：帧序号、行号 0..7、距离 mm
        case NRF_MSG_DIAG_ENC:
            return 12u; // 只读编码器快照：时标 µs、A/B 通道累计计数
        case NRF_MSG_DIAG_HEALTH:
            return 17u; // 传感器健康：时标 ms、在线位、错误累计、样本年龄 ms
        case NRF_MSG_DIAG_WDG:
            return 16u; // 任务健康：时标 ms、按枚举顺序的任务年龄 ms
        case NRF_MSG_TLM_ROUTE:
            return 17u;
        case NRF_MSG_TLM_DTS:
            return 10u; // u32 时间 + 三路 u16 距离。
        case NRF_MSG_TLM_HWT101:
            return 10u; // u32 样本时间 ms、i16 航向 cdeg、i32 角速度 mdps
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
        case NRF_MSG_CMD_WHEELS:
            return 8u; // u16 seq、i16 左占空比 ‰、i16 右占空比 ‰、u16 时长 ms
        case NRF_MSG_CMD_KEEP:
            return 4u; // u16 seq、u16 被续保的运动序号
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
        case NRF_MSG_ROUTE_REQUEST:
        case NRF_MSG_ROUTE_REPLY:
            memcpy(out, m->u.route, NRF_ROUTE_LEN); /* 路线任务直接使用约定的线路字节。 */
            break;
        case NRF_MSG_TLM_ROUTE:
            put_u32(out, m->u.route_status.t_ms);
            put_u32(out + 4, m->u.route_status.run_id);
            put_u32(out + 8, m->u.route_status.archive_id);
            out[12] = m->u.route_status.phase;
            out[13] = m->u.route_status.reason;
            out[14] = m->u.route_status.flags;
            out[15] = m->u.route_status.archive_flags;
            out[16] = m->u.route_status.media_state;
            break;
        case NRF_MSG_TLM_DTS:
            put_u32(out, m->u.dts.t_ms);
            for (unsigned i = 0; i < 3; ++i)
                put_u16(out + 4 + 2 * i, m->u.dts.mm[i]);
            break;
        case NRF_MSG_TLM_HWT101:
            put_u32(&out[0], m->u.hwt101.sample_ms);      // 时间戳小端，不使用主机结构体对齐
            put_u16(&out[4], (uint16_t)m->u.hwt101.yaw_cdeg); // 航向以补码保留负角度
            put_u32(&out[6], (uint32_t)m->u.hwt101.wz_mdps);  // 满量程角速度不能压缩成 i16
            break;
        case NRF_MSG_DIAG_WDG:
            // 编码任务健康：时标 ms、按枚举顺序的任务年龄 ms，逐字段写入以排除 C 结构体对齐填充。
            put_u32(&out[0], m->u.diag_wdg.t_ms);
            for (size_t j = 0; j < NRF_DIAG_WDG_SLOTS; j++)
            {
                put_u16(&out[4 + 2u * j], m->u.diag_wdg.ages_ms[j]);
            }
            break;
        case NRF_MSG_DIAG_HEALTH:
            // 编码传感器健康：时标 ms、在线位、错误累计、样本年龄 ms，逐字段写入以排除 C 结构体对齐填充。
            put_u32(&out[0], m->u.diag_health.t_ms);
            out[4] = m->u.diag_health.online;
            put_u32(&out[5], m->u.diag_health.imu_errors);
            put_u32(&out[9], m->u.diag_health.tof_errors);
            put_u16(&out[13], m->u.diag_health.imu_age_ms);
            put_u16(&out[15], m->u.diag_health.tof_age_ms);
            break;
        case NRF_MSG_DIAG_ENC:
            // 编码只读编码器快照：时标 µs、A/B 通道累计计数，逐字段写入以排除 C 结构体对齐填充。
            put_u32(&out[0], m->u.diag_enc.t_us);
            put_u32(&out[4], (uint32_t)m->u.diag_enc.count_a);
            put_u32(&out[8], (uint32_t)m->u.diag_enc.count_b);
            break;
        case NRF_MSG_DIAG_TOF_ROW:
            // 编码同次采集的一行：帧序号、行号 0..7、距离 mm，逐字段写入以排除 C 结构体对齐填充。
            put_u32(&out[0], m->u.diag_tof_row.frame_seq);
            out[4] = m->u.diag_tof_row.row;
            for (size_t j = 0; j < 8; j++)
            {
                put_u16(&out[5 + 2u * j], m->u.diag_tof_row.mm[j]);
            }
            break;
        case NRF_MSG_DIAG_IMU:
            // 编码六轴样本：时标 µs、加速度 mg、角速度 mdps，逐字段写入以排除 C 结构体对齐填充。
            put_u32(&out[0], m->u.diag_imu.t_us);
            for (size_t j = 0; j < 3; j++)
            {
                put_u16(&out[4 + 2u * j], (uint16_t)m->u.diag_imu.acc_mg[j]);
            }
            for (size_t j = 0; j < 3; j++)
            {
                put_u32(&out[10 + 4u * j], (uint32_t)m->u.diag_imu.gyr_mdps[j]);
            }
            break;
        case NRF_MSG_DIAG_SUB:
            // 编码订阅命令：序号、流掩码、档位，逐字段写入以排除 C 结构体对齐填充。
            put_u16(&out[0], m->u.diag_sub.seq);
            out[2] = m->u.diag_sub.mask;
            out[3] = m->u.diag_sub.profile;
            break;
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
        case NRF_MSG_CMD_WHEELS:
            put_u16(&out[0], m->u.cmd_wheels.seq);                      // 本次动作标识
            put_u16(&out[2], (uint16_t)m->u.cmd_wheels.left_permille);  // 左轮方向按补码编码
            put_u16(&out[4], (uint16_t)m->u.cmd_wheels.right_permille); // 右轮独立于左轮
            put_u16(&out[6], m->u.cmd_wheels.duration_ms);              // 整段动作的最终期限，毫秒
            break;
        case NRF_MSG_CMD_KEEP:
            put_u16(&out[0], m->u.cmd_keep.seq);        // 续保包自身的确认序号
            put_u16(&out[2], m->u.cmd_keep.motion_seq); // 只引用需要续保的原动作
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
        case NRF_MSG_ROUTE_REQUEST:
        case NRF_MSG_ROUTE_REPLY:
            memcpy(out->u.route, p, NRF_ROUTE_LEN); /* 此处已严格检查 22 字节长度。 */
            break;
        case NRF_MSG_TLM_ROUTE:
            out->u.route_status.t_ms = get_u32(p);
            out->u.route_status.run_id = get_u32(p + 4);
            out->u.route_status.archive_id = get_u32(p + 8);
            out->u.route_status.phase = p[12];
            out->u.route_status.reason = p[13];
            out->u.route_status.flags = p[14];
            out->u.route_status.archive_flags = p[15];
            out->u.route_status.media_state = p[16];
            break;
        case NRF_MSG_TLM_DTS:
            out->u.dts.t_ms = get_u32(p);
            for (unsigned i = 0; i < 3; ++i)
                out->u.dts.mm[i] = get_u16(p + 4 + 2 * i);
            break;
        case NRF_MSG_TLM_HWT101:
            out->u.hwt101.sample_ms = get_u32(&p[0]);        // 原样保留主控时间戳
            out->u.hwt101.yaw_cdeg = (int16_t)get_u16(&p[4]); // 恢复带符号的航向
            out->u.hwt101.wz_mdps = (int32_t)get_u32(&p[6]);  // 恢复带符号的角速度
            break;
        case NRF_MSG_DIAG_WDG:
            // 解码任务健康：时标 ms、按枚举顺序的任务年龄 ms，带符号字段按补码恢复。
            out->u.diag_wdg.t_ms = get_u32(&p[0]);
            for (size_t j = 0; j < NRF_DIAG_WDG_SLOTS; j++)
            {
                out->u.diag_wdg.ages_ms[j] = get_u16(&p[4 + 2u * j]);
            }
            break;
        case NRF_MSG_DIAG_HEALTH:
            // 解码传感器健康：时标 ms、在线位、错误累计、样本年龄 ms，带符号字段按补码恢复。
            out->u.diag_health.t_ms = get_u32(&p[0]);
            out->u.diag_health.online = p[4];
            out->u.diag_health.imu_errors = get_u32(&p[5]);
            out->u.diag_health.tof_errors = get_u32(&p[9]);
            out->u.diag_health.imu_age_ms = get_u16(&p[13]);
            out->u.diag_health.tof_age_ms = get_u16(&p[15]);
            break;
        case NRF_MSG_DIAG_ENC:
            // 解码只读编码器快照：时标 µs、A/B 通道累计计数，带符号字段按补码恢复。
            out->u.diag_enc.t_us = get_u32(&p[0]);
            out->u.diag_enc.count_a = (int32_t)get_u32(&p[4]);
            out->u.diag_enc.count_b = (int32_t)get_u32(&p[8]);
            break;
        case NRF_MSG_DIAG_TOF_ROW:
            // 解码同次采集的一行：帧序号、行号 0..7、距离 mm，带符号字段按补码恢复。
            out->u.diag_tof_row.frame_seq = get_u32(&p[0]);
            out->u.diag_tof_row.row = p[4];
            for (size_t j = 0; j < 8; j++)
            {
                out->u.diag_tof_row.mm[j] = get_u16(&p[5 + 2u * j]);
            }
            break;
        case NRF_MSG_DIAG_IMU:
            // 解码六轴样本：时标 µs、加速度 mg、角速度 mdps，带符号字段按补码恢复。
            out->u.diag_imu.t_us = get_u32(&p[0]);
            for (size_t j = 0; j < 3; j++)
            {
                out->u.diag_imu.acc_mg[j] = (int16_t)get_u16(&p[4 + 2u * j]);
            }
            for (size_t j = 0; j < 3; j++)
            {
                out->u.diag_imu.gyr_mdps[j] = (int32_t)get_u32(&p[10 + 4u * j]);
            }
            break;
        case NRF_MSG_DIAG_SUB:
            // 解码订阅命令：序号、流掩码、档位，带符号字段按补码恢复。
            out->u.diag_sub.seq = get_u16(&p[0]);
            out->u.diag_sub.mask = p[2];
            out->u.diag_sub.profile = p[3];
            break;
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
        case NRF_MSG_CMD_WHEELS:
            out->u.cmd_wheels.seq = get_u16(&p[0]);                     // 同时作为续保时的标识
            out->u.cmd_wheels.left_permille = (int16_t)get_u16(&p[2]);  // 左轮补码恢复为有符号值
            out->u.cmd_wheels.right_permille = (int16_t)get_u16(&p[4]); // 独立的右轮占空比
            out->u.cmd_wheels.duration_ms = get_u16(&p[6]);             // 由主控时基限制动作时长
            break;
        case NRF_MSG_CMD_KEEP:
            out->u.cmd_keep.seq = get_u16(&p[0]);        // 本条命令去重
            out->u.cmd_keep.motion_seq = get_u16(&p[2]); // 匹配正在运行的动作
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

/** @brief 校验完整的 22 字节预置路线请求；轮号非零，余下 16 字节保留。 */
static bool preset_request(const uint8_t *p)
{
    static const uint8_t reserved[16] = {0};
    return (p[0] == NRF_PRESET_START || p[0] == NRF_PRESET_STOP) &&
           (p[0] == NRF_PRESET_STOP || get_u32(p + 2) != 0u) && memcmp(p + 6, reserved, sizeof reserved) == 0;
}

nrf_rx_verdict_t nrf_msg_accept(run_mode_t mode, uint8_t id, const uint8_t *p, size_t n,
                                nrf_msg_t *out)
{
    // 两种工作模式共用严格白名单，不经过旧人工控制闸门。
    if ((mode != MODE_DEBUG && mode != MODE_MATCH) || id != NRF_MSG_ROUTE_REQUEST)
    {
        return NRF_RX_DENIED;
    }
    if (n != NRF_ROUTE_LEN || p == NULL)
        return NRF_RX_BAD_LEN;
    if (!preset_request(p))
        return NRF_RX_DENIED;
    return nrf_msg_unpack(id, p, n, out) ? NRF_RX_OK : NRF_RX_BAD_LEN;
}

/* 路线线序及状态码见 nrf-link.md §3.2。其余操作的参数和日志生命周期由 route_test 核验。 */
enum { ROUTE_BUSY = 1, ROUTE_INVALID = 2, ROUTE_STATUS_OFFSET = 6 };

bool nrf_route_pending(const nrf_route_exchange_t *exchange)
{
    return exchange->start[0] || exchange->stop[0];
}

bool nrf_route_receive(nrf_route_exchange_t *exchange, const uint8_t request[NRF_ROUTE_LEN],
                       bool (*enqueue)(const uint8_t *), uint8_t reply[NRF_ROUTE_LEN])
{
    bool stop = request[0] == NRF_PRESET_STOP;
    uint8_t *pending = stop ? exchange->stop : exchange->start;
    uint8_t status = ROUTE_BUSY;
    if (!preset_request(request) || (!stop && get_u32(request + 2) <= exchange->cancelled_through))
        status = ROUTE_INVALID;
    else if (memcmp(request, pending, ROUTE_STATUS_OFFSET) == 0)
        return false; // 重传只等待同一 op/tag/id 的结果。
    else if (!stop && memcmp(request, exchange->reply, ROUTE_STATUS_OFFSET) == 0)
    {
        memcpy(reply, exchange->reply, NRF_ROUTE_LEN);
        return true;
    }
    else if ((stop || !nrf_route_pending(exchange)) && enqueue(request))
    {
        // 所有新 STOP 都交给物理邮箱判断目标；它决定是否撤销 B 并产生独立的 B 终态。
        memcpy(pending, request, ROUTE_STATUS_OFFSET);
        return false;
    }

    memset(reply, 0, NRF_ROUTE_LEN);
    memcpy(reply, request, ROUTE_STATUS_OFFSET);
    reply[ROUTE_STATUS_OFFSET] = status;
    return true;
}

bool nrf_route_complete(nrf_route_exchange_t *exchange, const uint8_t reply[NRF_ROUTE_LEN])
{
    bool start = reply[0] == NRF_PRESET_START;
    uint8_t *pending = start ? exchange->start : exchange->stop;
    if (!pending[0] || memcmp(pending, reply, ROUTE_STATUS_OFFSET) != 0)
        return false; // 迟到的回执不得改变任何其他事务。
    if (start && reply[ROUTE_STATUS_OFFSET] == ROUTE_INVALID)
    {
        uint32_t id = get_u32(reply + 2);
        if (id > exchange->cancelled_through)
            exchange->cancelled_through = id;
    }
    if (start && reply[ROUTE_STATUS_OFFSET] == 0u)
        memcpy(exchange->reply, reply, NRF_ROUTE_LEN); // 无线丢失回执时可重取。
    pending[0] = 0;
    return true;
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
