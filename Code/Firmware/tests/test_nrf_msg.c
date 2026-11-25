/**
 * @file test_nrf_msg.c
 * @brief nRF 链路应用层的电脑端单元测试：消息打包解包、无线包长度字节、上行消息的比赛模式把关。
 *
 * seam：nrf_msg_pack / nrf_msg_unpack（字段 ⇄ payload）、nrf_msg_accept（模式 + 编号 + payload → 结论）、
 * nrf_pkt_build / nrf_pkt_data（有效数据 ⇄ 32 字节无线包）。
 * 期望值的独立来源：protocol/vectors/nrf_msgs.txt（gen_nrf_vectors.py 按 nrf-link.md 字段表逐字段 struct
 * 拼接，不依赖本实现；与 Python 端共用）。把关规则来自 nrf-link.md §6「比赛模式的约束」，去重规则来自 §5。
 */
#include "unity.h"
#include "vec_util.h"
#include "nrf_msg.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/** 一行向量最多的字段数（TLM_STATE 10 个） */
#define MAX_FIELDS 12
/** 向量文件一行的最大长度 */
#define LINE_MAX_LEN 512

/** @brief Unity 在每个测试前调用。 */
void setUp(void)
{
}

/** @brief Unity 在每个测试后调用。 */
void tearDown(void)
{
}

/** 消息名 → 编号对照（与 nrf-link.md §3 一致） */
static const struct
{
    const char *name;
    nrf_msg_id_t id;
} names[] = {
    {"TLM_STATE", NRF_MSG_TLM_STATE},   {"CMD_ACK", NRF_MSG_CMD_ACK},
    {"PONG", NRF_MSG_PONG},             {"PARAM_VALUE", NRF_MSG_PARAM_VALUE},
    {"TEST_BURST", NRF_MSG_TEST_BURST}, {"PING", NRF_MSG_PING},
    {"PARAM_GET", NRF_MSG_PARAM_GET},   {"PARAM_SET", NRF_MSG_PARAM_SET},
    {"CMD_DRIVE", NRF_MSG_CMD_DRIVE},   {"CMD_SERVO", NRF_MSG_CMD_SERVO},
    {"DIAG_SUB", NRF_MSG_DIAG_SUB},
    {"CMD_WHEELS", NRF_MSG_CMD_WHEELS}, {"CMD_KEEP", NRF_MSG_CMD_KEEP},
    {"TLM_IMU", NRF_MSG_DIAG_IMU},
    {"TLM_TOF_ROW", NRF_MSG_DIAG_TOF_ROW},
    {"TLM_ENCODER", NRF_MSG_DIAG_ENC},
    {"TLM_HEALTH", NRF_MSG_DIAG_HEALTH},
    {"TLM_WDG", NRF_MSG_DIAG_WDG},
    {"TLM_HWT101", NRF_MSG_TLM_HWT101}, {"TLM_DTS", NRF_MSG_TLM_DTS}, {"TLM_ROUTE", NRF_MSG_TLM_ROUTE},
    {"CMD_MODE", NRF_MSG_CMD_MODE},
};

/**
 * @brief 按字段表顺序把向量字段值填进消息。
 * @param id  消息编号
 * @param v   字段值
 * @param m   输出
 */
static void msg_from_fields(nrf_msg_id_t id, const long long *v, nrf_msg_t *m)
{
    memset(m, 0, sizeof *m);
    m->id = (uint8_t)id;
    switch (id)
    {
        case NRF_MSG_DIAG_WDG:
            m->u.diag_wdg.t_ms = (uint32_t)v[0];
            for (size_t j = 0; j < NRF_DIAG_WDG_SLOTS; j++)
            {
                m->u.diag_wdg.ages_ms[j] = (uint16_t)v[1 + j];
            }
            break;
        case NRF_MSG_TLM_ROUTE:
            m->u.route_status.t_ms = v[0];
            m->u.route_status.run_id = v[1];
            m->u.route_status.archive_id = v[2];
            m->u.route_status.phase = v[3];
            m->u.route_status.reason = v[4];
            m->u.route_status.flags = v[5];
            m->u.route_status.archive_flags = v[6];
            m->u.route_status.media_state = v[7];
            break;
        case NRF_MSG_TLM_DTS:
            m->u.dts.t_ms = (uint32_t)v[0];
            for (size_t i = 0; i < 3; ++i)
                m->u.dts.mm[i] = (uint16_t)v[i + 1];
            break;
        case NRF_MSG_TLM_HWT101:
            m->u.hwt101.sample_ms = (uint32_t)v[0];
            m->u.hwt101.yaw_cdeg = (int16_t)v[1];
            m->u.hwt101.wz_mdps = (int32_t)v[2];
            break;
        case NRF_MSG_DIAG_HEALTH:
            m->u.diag_health.t_ms = (uint32_t)v[0];
            m->u.diag_health.online = (uint8_t)v[1];
            m->u.diag_health.imu_errors = (uint32_t)v[2];
            m->u.diag_health.tof_errors = (uint32_t)v[3];
            m->u.diag_health.imu_age_ms = (uint16_t)v[4];
            m->u.diag_health.tof_age_ms = (uint16_t)v[5];
            break;
        case NRF_MSG_DIAG_ENC:
            m->u.diag_enc.t_us = (uint32_t)v[0];
            m->u.diag_enc.count_a = (int32_t)v[1];
            m->u.diag_enc.count_b = (int32_t)v[2];
            break;
        case NRF_MSG_DIAG_TOF_ROW:
            m->u.diag_tof_row.frame_seq = (uint32_t)v[0];
            m->u.diag_tof_row.row = (uint8_t)v[1];
            for (size_t j = 0; j < 8; j++)
            {
                m->u.diag_tof_row.mm[j] = (uint16_t)v[2 + j];
            }
            break;
        case NRF_MSG_DIAG_IMU:
            m->u.diag_imu.t_us = (uint32_t)v[0];
            for (size_t j = 0; j < 3; j++)
            {
                m->u.diag_imu.acc_mg[j] = (int16_t)v[1 + j];
            }
            for (size_t j = 0; j < 3; j++)
            {
                m->u.diag_imu.gyr_mdps[j] = (int32_t)v[4 + j];
            }
            break;
        case NRF_MSG_DIAG_SUB:
            m->u.diag_sub.seq = (uint16_t)v[0];
            m->u.diag_sub.mask = (uint8_t)v[1];
            m->u.diag_sub.profile = (uint8_t)v[2];
            break;
        case NRF_MSG_TLM_STATE:
            m->u.tlm_state = (nrf_tlm_state_t){(uint32_t)v[0], (uint8_t)v[1], (uint32_t)v[2],
                                               (uint8_t)v[3], (uint16_t)v[4], (uint16_t)v[5],
                                               (uint16_t)v[6], (uint16_t)v[7], (uint16_t)v[8],
                                               (uint16_t)v[9]};
            break;
        case NRF_MSG_CMD_ACK:
            m->u.cmd_ack = (nrf_cmd_ack_t){(uint16_t)v[0], (uint8_t)v[1], (uint8_t)v[2]};
            break;
        case NRF_MSG_PONG:
            m->u.pong = (nrf_pong_t){(uint16_t)v[0], (uint32_t)v[1], (uint32_t)v[2]};
            break;
        case NRF_MSG_PARAM_VALUE:
            m->u.param_value =
                (nrf_param_value_t){(uint16_t)v[0], (uint16_t)v[1], (uint8_t)v[2], (int32_t)v[3]};
            break;
        case NRF_MSG_TEST_BURST:
            m->u.test_burst = (nrf_test_burst_t){(uint32_t)v[0], (uint32_t)v[1]};
            break;
        case NRF_MSG_PING:
            m->u.ping = (nrf_ping_t){(uint16_t)v[0], (uint32_t)v[1]};
            break;
        case NRF_MSG_PARAM_GET:
            m->u.param_get = (nrf_param_get_t){(uint16_t)v[0], (uint16_t)v[1]};
            break;
        case NRF_MSG_PARAM_SET:
            m->u.param_set = (nrf_param_set_t){(uint16_t)v[0], (uint16_t)v[1], (int32_t)v[2]};
            break;
        case NRF_MSG_CMD_DRIVE:
            m->u.cmd_drive = (nrf_cmd_drive_t){(uint16_t)v[0], (int16_t)v[1], (int16_t)v[2]};
            break;
        case NRF_MSG_CMD_WHEELS:
            m->u.cmd_wheels =
                (nrf_cmd_wheels_t){(uint16_t)v[0], (int16_t)v[1], (int16_t)v[2], (uint16_t)v[3]};
            break;
        case NRF_MSG_CMD_KEEP:
            m->u.cmd_keep = (nrf_cmd_keep_t){(uint16_t)v[0], (uint16_t)v[1]};
            break;
        case NRF_MSG_CMD_SERVO:
            m->u.cmd_servo = (nrf_cmd_servo_t){(uint16_t)v[0], (int16_t)v[1]};
            break;
        case NRF_MSG_CMD_MODE:
            m->u.cmd_mode = (nrf_cmd_mode_t){(uint16_t)v[0], (uint8_t)v[1]};
            break;
        default:
            TEST_FAIL_MESSAGE("vector uses an unknown message");
    }
}

/** 向量文件里读出的一行 */
typedef struct
{
    char name[32];          /**< 消息名或 RADIO_PKT */
    long long v[MAX_FIELDS]; /**< 字段值 */
    int nv;                 /**< 字段个数 */
    uint8_t bytes[64];      /**< 最后一列（payload 或无线包）的字节 */
    size_t nbytes;          /**< 字节数 */
} vec_line_t;

/**
 * @brief 读出向量文件的全部数据行。
 * @param out 输出数组
 * @param cap 容量
 * @return 行数
 */
static int load_vectors(vec_line_t *out, int cap)
{
    FILE *f = fopen(VECTORS_DIR "/nrf_msgs.txt", "r");
    TEST_ASSERT_NOT_NULL_MESSAGE(f, "cannot open nrf_msgs.txt");
    char line[LINE_MAX_LEN];
    int n = 0;
    // 逐行：跳过注释和空行；空白分隔的词，第一个是名字，最后一个是十六进制，中间是字段
    while (fgets(line, sizeof line, f) != NULL && n < cap)
    {
        if (line[0] == '#' || line[0] == '\n' || line[0] == '\r')
        {
            continue;
        }
        char *words[MAX_FIELDS + 2];
        int nw = 0;
        for (char *t = strtok(line, " \t\r\n"); t != NULL && nw < MAX_FIELDS + 2;
             t = strtok(NULL, " \t\r\n"))
        {
            words[nw++] = t;
        }
        TEST_ASSERT_TRUE(nw >= 2);
        vec_line_t *L = &out[n++];
        memset(L, 0, sizeof *L);
        strncpy(L->name, words[0], sizeof L->name - 1);
        L->nv = nw - 2;
        for (int i = 0; i < L->nv; i++)
        {
            L->v[i] = strtoll(words[1 + i], NULL, 10);
        }
        L->nbytes = vec_hex_to_bytes(words[nw - 1], L->bytes, sizeof L->bytes);
    }
    fclose(f);
    return n;
}

/**
 * @brief 消息名 → 编号。
 * @param name 消息名
 * @param id   输出
 * @return 找到返回 true
 */
static bool lookup(const char *name, nrf_msg_id_t *id)
{
    for (size_t i = 0; i < sizeof names / sizeof names[0]; i++)
    {
        if (strcmp(names[i].name, name) == 0)
        {
            *id = names[i].id;
            return true;
        }
    }
    return false;
}

/** @brief 每条向量：字段打包后逐字节等于 payload，payload 解包后字段与向量一致（打包结果再比一次）。 */
static void test_pack_unpack_match_vectors(void)
{
    static vec_line_t vec[32];
    int n = load_vectors(vec, 32);
    int checked = 0;
    for (int i = 0; i < n; i++)
    {
        nrf_msg_id_t id;
        if (!lookup(vec[i].name, &id))
        {
            TEST_ASSERT_EQUAL_STRING("RADIO_PKT", vec[i].name);
            continue;
        }
        nrf_msg_t m;
        msg_from_fields(id, vec[i].v, &m);
        // 打包：与向量 payload 完全一致
        uint8_t buf[NRF_MSG_MAX_PAYLOAD];
        size_t len = nrf_msg_pack(&m, buf, sizeof buf);
        TEST_ASSERT_EQUAL_size_t_MESSAGE(vec[i].nbytes, len, vec[i].name);
        TEST_ASSERT_EQUAL_HEX8_ARRAY_MESSAGE(vec[i].bytes, buf, len, vec[i].name);
        // 解包：取回的字段打包后仍是同一 payload（字段逐个相等的等价检查）
        nrf_msg_t back;
        // 所有消息都必须恰好符合向量长度；拒绝输出缓冲不足、截断和多余尾字节。
        TEST_ASSERT_EQUAL_size_t(0, nrf_msg_pack(&m, buf, len - 1u));
        TEST_ASSERT_FALSE(nrf_msg_unpack((uint8_t)id, vec[i].bytes, len - 1u, &back));
        TEST_ASSERT_FALSE(nrf_msg_unpack((uint8_t)id, vec[i].bytes, len + 1u, &back));
        TEST_ASSERT_TRUE_MESSAGE(nrf_msg_unpack((uint8_t)id, vec[i].bytes, vec[i].nbytes, &back),
                                 vec[i].name);
        TEST_ASSERT_EQUAL_MEMORY_MESSAGE(&m.u, &back.u, sizeof m.u, vec[i].name);
        checked++;
    }
    TEST_ASSERT_EQUAL_INT(24, checked);
}

/** @brief 向量里的无线包：nrf_pkt_build 拼出同样 32 字节，nrf_pkt_data 取回帧。 */
static void test_radio_packet_vector(void)
{
    static vec_line_t vec[32];
    int n = load_vectors(vec, 32);
    for (int i = 0; i < n; i++)
    {
        if (strcmp(vec[i].name, "RADIO_PKT") != 0)
        {
            continue;
        }
        TEST_ASSERT_EQUAL_size_t(NRF_PKT_LEN, vec[i].nbytes);
        // 取数据：长度字节 13 = 帧长（9 字节开销 + 4 字节 CMD_ACK）
        const uint8_t *data = NULL;
        size_t dn = nrf_pkt_data(vec[i].bytes, &data);
        TEST_ASSERT_EQUAL_size_t(13, dn);
        TEST_ASSERT_EQUAL_PTR(&vec[i].bytes[1], data);
        // 重新装包：逐字节相同（含补 0）
        uint8_t pkt[NRF_PKT_LEN];
        TEST_ASSERT_EQUAL_size_t(NRF_PKT_LEN, nrf_pkt_build(data, dn, pkt));
        TEST_ASSERT_EQUAL_HEX8_ARRAY(vec[i].bytes, pkt, NRF_PKT_LEN);
        return;
    }
    TEST_FAIL_MESSAGE("RADIO_PKT vector missing");
}

/** @brief 无线包长度字节非法：0 和 > 31 都取不出数据；装包时 0 和 > 31 字节拒绝。 */
static void test_radio_packet_rejects_bad_length(void)
{
    uint8_t pkt[NRF_PKT_LEN] = {0};
    const uint8_t *data = NULL;
    TEST_ASSERT_EQUAL_size_t(0, nrf_pkt_data(pkt, &data));
    pkt[0] = 32;
    TEST_ASSERT_EQUAL_size_t(0, nrf_pkt_data(pkt, &data));
    pkt[0] = 31;
    TEST_ASSERT_EQUAL_size_t(31, nrf_pkt_data(pkt, &data));

    uint8_t big[NRF_PKT_LEN] = {0};
    TEST_ASSERT_EQUAL_size_t(0, nrf_pkt_build(big, 0, pkt));
    TEST_ASSERT_EQUAL_size_t(0, nrf_pkt_build(big, 32, pkt));
    TEST_ASSERT_EQUAL_size_t(NRF_PKT_LEN, nrf_pkt_build(big, 31, pkt));
}

/** @brief 长度不对、编号未定义：解包失败；容量不够：打包返回 0。 */
static void test_unpack_rejects_wrong_length_and_unknown_id(void)
{
    uint8_t p[8] = {0};
    nrf_msg_t m;
    TEST_ASSERT_FALSE(nrf_msg_unpack(NRF_MSG_PING, p, 5, &m));
    TEST_ASSERT_FALSE(nrf_msg_unpack(NRF_MSG_PING, p, 7, &m));
    TEST_ASSERT_TRUE(nrf_msg_unpack(NRF_MSG_PING, p, 6, &m));
    TEST_ASSERT_FALSE(nrf_msg_unpack(0x7F, p, 0, &m));
    // 本批未定义字段的 TLM_POSE / TLM_SENSORS、v0.3 停用的 0x12（原 TLM_POWER）也算未定义
    TEST_ASSERT_FALSE(nrf_msg_unpack(NRF_MSG_TLM_POSE, p, 0, &m));
    TEST_ASSERT_FALSE(nrf_msg_unpack(0x12, p, 4, &m));

    m.id = NRF_MSG_TLM_STATE;
    uint8_t small[21];
    TEST_ASSERT_EQUAL_size_t(0, nrf_msg_pack(&m, small, sizeof small));
}

/** @brief 穷举两个模式的 ID/op，并逐个破坏保留字节；只放行明确规定的启停。 */
static void test_preset_gate(void)
{
    nrf_msg_t out;
    uint8_t req[22] = {8, 0xff, 42};
    for (unsigned mode = 0; mode <= 1; ++mode)
    {
        for (unsigned i = 0; i <= UINT8_MAX; ++i)
        {
            req[0] = 8;
            int expected = i == 0x28 ? NRF_RX_OK : NRF_RX_DENIED;
            TEST_ASSERT_EQUAL(expected, nrf_msg_accept(mode, i, req, 22, &out));
            req[0] = i;
            expected = i == 8 || i == 9 ? NRF_RX_OK : NRF_RX_DENIED;
            TEST_ASSERT_EQUAL(expected, nrf_msg_accept(mode, 0x28, req, 22, &out));
        }
        req[0] = 9;
        req[2] = 0;
        TEST_ASSERT_EQUAL(NRF_RX_OK, nrf_msg_accept(mode, 0x28, req, 22, &out));
        req[0] = 8;
        TEST_ASSERT_EQUAL(NRF_RX_DENIED, nrf_msg_accept(mode, 0x28, req, 22, &out));
        req[2] = 42;
        for (unsigned i = 6; i < sizeof req; ++i)
        {
            req[i] = 1;
            TEST_ASSERT_EQUAL(NRF_RX_DENIED, nrf_msg_accept(mode, 0x28, req, 22, &out));
            req[i] = 0;
        }
        TEST_ASSERT_EQUAL(NRF_RX_BAD_LEN, nrf_msg_accept(mode, 0x28, req, 21, &out));
        TEST_ASSERT_EQUAL(NRF_RX_BAD_LEN, nrf_msg_accept(mode, 0x28, req, 23, &out));
    }
}

static unsigned route_enqueues; /**< 单槽替身的受理次数。 */
static bool route_slot_open;

/** @brief 模拟非阻塞邮箱；仅在单线程测试调用，记录真正受理的请求数。 */
static bool test_enqueue(const uint8_t *request)
{
    (void)request;
    if (route_slot_open)
    {
        ++route_enqueues;
    }
    return route_slot_open;
}

/** @brief 以真实邮箱的非阻塞约定模拟丢回执、停车抢占、旧结果和换 tag 重放。 */
static void test_preset_exchange(void)
{
    nrf_route_exchange_t ex = {0};
    uint8_t start[22] = {8, 31, 7}, stop[22] = {9, 32, 8}, reply[22];
    route_enqueues = 0;
    route_slot_open = false;
    TEST_ASSERT_TRUE(nrf_route_receive(&ex, start, test_enqueue, reply));
    TEST_ASSERT_EQUAL(1, reply[6]);
    route_slot_open = true;
    TEST_ASSERT_FALSE(nrf_route_receive(&ex, start, test_enqueue, reply));
    TEST_ASSERT_FALSE(nrf_route_receive(&ex, start, test_enqueue, reply));
    // 轮 7 的 START 正在等待时，活动轮 8 的 STOP 仍能进真实执行入口。
    TEST_ASSERT_FALSE(nrf_route_receive(&ex, stop, test_enqueue, reply));
    TEST_ASSERT_FALSE(nrf_route_receive(&ex, stop, test_enqueue, reply));
    TEST_ASSERT_EQUAL(2, route_enqueues);
    TEST_ASSERT_TRUE(nrf_route_complete(&ex, stop));
    TEST_ASSERT_TRUE(nrf_route_pending(&ex)); // STOP 完成时仍欠 B 一个终态。
    TEST_ASSERT_FALSE(nrf_route_complete(&ex, stop));
    uint8_t cancelled[22];
    memcpy(cancelled, start, sizeof cancelled);
    cancelled[6] = 2;
    TEST_ASSERT_TRUE(nrf_route_complete(&ex, cancelled));
    TEST_ASSERT_FALSE(nrf_route_complete(&ex, start)); // B 的迟到 OK 不能改写 INVALID。
    TEST_ASSERT_FALSE(nrf_route_pending(&ex));
    start[1]++;
    TEST_ASSERT_TRUE(nrf_route_receive(&ex, start, test_enqueue, reply));
    TEST_ASSERT_EQUAL(2, reply[6]);
    start[2]++;
    TEST_ASSERT_FALSE(nrf_route_receive(&ex, start, test_enqueue, reply));
    TEST_ASSERT_TRUE(nrf_route_complete(&ex, start));
    TEST_ASSERT_TRUE(nrf_route_receive(&ex, start, test_enqueue, reply));
    TEST_ASSERT_EQUAL_MEMORY(start, reply, sizeof start);
    TEST_ASSERT_EQUAL(3, route_enqueues);
}

/** @brief 运行全部测试。 */
int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_pack_unpack_match_vectors);
    RUN_TEST(test_radio_packet_vector);
    RUN_TEST(test_radio_packet_rejects_bad_length);
    RUN_TEST(test_unpack_rejects_wrong_length_and_unknown_id);
    RUN_TEST(test_preset_gate);
    RUN_TEST(test_preset_exchange);
    return UNITY_END();
}
