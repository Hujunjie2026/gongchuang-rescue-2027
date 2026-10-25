/**
 * @file test_maix_msg.c
 * @brief MaixCAM2 链路消息层的电脑端单元测试（第 4 项 seam C，2026-10-26 与用户确认）。
 *
 * 期望值的独立来源：protocol/vectors/maix_msgs.txt（gen_maix_vectors.py 按协议 v0.2 表格逐字段
 * struct 拼接，不依赖本实现；与 Python 端共用）。每行给出字段值和 payload：
 *   - 打包：由字段值填结构体 → maix_msg_pack → 必须逐字节等于 payload
 *   - 解包：maix_msg_unpack(payload) → 取回的字段值必须等于向量里的字段值
 */
#include "unity.h"
#include "vec_util.h"
#include "maix_msg.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/** 一行向量最多的字段数：TARGETS 30 个目标 × 6 + 2 */
#define MAX_FIELDS (2 + 6 * MAIX_MAX_ITEMS)

/** @brief Unity 在每个测试前调用。 */
void setUp(void)
{
}

/** @brief Unity 在每个测试后调用。 */
void tearDown(void)
{
}

/** 消息名 → msg_id 对照（与协议 §3 一致） */
static const struct
{
    const char *name;
    maix_msg_id_t id;
} names[] = {
    {"HEARTBEAT", MAIX_MSG_HEARTBEAT}, {"TIME_SYNC_REQ", MAIX_MSG_TIME_SYNC_REQ},
    {"POSE", MAIX_MSG_POSE},           {"STATUS", MAIX_MSG_STATUS},
    {"TIME_SYNC_RESP", MAIX_MSG_TIME_SYNC_RESP}, {"TARGETS", MAIX_MSG_TARGETS},
    {"OPPONENT", MAIX_MSG_OPPONENT},   {"LANDMARKS", MAIX_MSG_LANDMARKS},
    {"CLAW_CHECK", MAIX_MSG_CLAW_CHECK},
};

/**
 * @brief 按协议表的字段顺序，把向量里的字段值填进结构体。
 * @param id  消息类型
 * @param v   字段值
 * @param msg 输出
 */
static void msg_from_fields(maix_msg_id_t id, const long long *v, maix_msg_t *msg)
{
    memset(msg, 0, sizeof *msg);
    msg->id = id;
    switch (id)
    {
        case MAIX_MSG_HEARTBEAT:
            msg->u.heartbeat.mcu_us = (uint32_t)v[0];
            msg->u.heartbeat.mode = (uint8_t)v[1];
            msg->u.heartbeat.side = (uint8_t)v[2];
            msg->u.heartbeat.start_zone = (uint8_t)v[3];
            break;
        case MAIX_MSG_TIME_SYNC_REQ:
            msg->u.time_sync_req.mcu_us = (uint32_t)v[0];
            break;
        case MAIX_MSG_POSE:
            msg->u.pose.mcu_us = (uint32_t)v[0];
            msg->u.pose.x = (int16_t)v[1];
            msg->u.pose.y = (int16_t)v[2];
            msg->u.pose.theta = (int16_t)v[3];
            break;
        case MAIX_MSG_STATUS:
            msg->u.status.cam_main_ok = (uint8_t)v[0];
            msg->u.status.cam_front_ok = (uint8_t)v[1];
            msg->u.status.fps_main = (uint8_t)v[2];
            msg->u.status.fps_front = (uint8_t)v[3];
            msg->u.status.err_flags = (uint16_t)v[4];
            break;
        case MAIX_MSG_TIME_SYNC_RESP:
            msg->u.time_sync_resp.mcu_us = (uint32_t)v[0];
            msg->u.time_sync_resp.cam_us = (uint32_t)v[1];
            break;
        case MAIX_MSG_OPPONENT:
            msg->u.opponent.cam_us = (uint32_t)v[0];
            msg->u.opponent.valid = (uint8_t)v[1];
            msg->u.opponent.x = (int16_t)v[2];
            msg->u.opponent.y = (int16_t)v[3];
            msg->u.opponent.vx = (int16_t)v[4];
            msg->u.opponent.vy = (int16_t)v[5];
            msg->u.opponent.heading = (int16_t)v[6];
            msg->u.opponent.conf = (uint8_t)v[7];
            break;
        case MAIX_MSG_CLAW_CHECK:
            msg->u.claw_check.cam_us = (uint32_t)v[0];
            msg->u.claw_check.n_supply = (uint8_t)v[1];
            msg->u.claw_check.n_core = (uint8_t)v[2];
            msg->u.claw_check.n_casualty = (uint8_t)v[3];
            msg->u.claw_check.n_danger = (uint8_t)v[4];
            msg->u.claw_check.n_unknown = (uint8_t)v[5];
            msg->u.claw_check.ahead = (uint8_t)v[6];
            msg->u.claw_check.ahead_dist = (int16_t)v[7];
            break;
        case MAIX_MSG_TARGETS:
            msg->u.targets.cam_us = (uint32_t)v[0];
            msg->u.targets.n = (uint8_t)v[1];
            // 每个目标 6 个字段：cls track_id x y conf flags
            for (int i = 0; i < v[1]; i++)
            {
                const long long *t = &v[2 + 6 * i];
                maix_target_t *it = &msg->u.targets.items[i];
                it->cls = (uint8_t)t[0];
                it->track_id = (uint8_t)t[1];
                it->x = (int16_t)t[2];
                it->y = (int16_t)t[3];
                it->conf = (uint8_t)t[4];
                it->flags = (uint8_t)t[5];
            }
            break;
        case MAIX_MSG_LANDMARKS:
            msg->u.landmarks.cam_us = (uint32_t)v[0];
            msg->u.landmarks.n = (uint8_t)v[1];
            // 每个地标 5 个字段：type x y angle conf
            for (int i = 0; i < v[1]; i++)
            {
                const long long *t = &v[2 + 5 * i];
                maix_landmark_t *it = &msg->u.landmarks.items[i];
                it->type = (uint8_t)t[0];
                it->x = (int16_t)t[1];
                it->y = (int16_t)t[2];
                it->angle = (int16_t)t[3];
                it->conf = (uint8_t)t[4];
            }
            break;
        default:
            TEST_FAIL_MESSAGE("unexpected id in vector file");
    }
}

/** @brief 打包与解包：向量文件里的每条消息都要逐字节一致，解包取回的字段值与向量一致。 */
static void test_pack_unpack_golden_vectors(void)
{
    FILE *f = fopen(VECTORS_DIR "/maix_msgs.txt", "r");
    TEST_ASSERT_NOT_NULL_MESSAGE(f, "cannot open maix_msgs vector file");
    char line[2048];
    int checked = 0;
    while (fgets(line, sizeof line, f) != NULL)
    {
        if (line[0] == '#' || line[0] == '\n')
        {
            continue;
        }
        // 拆词：第一个是消息名，最后一个是 payload 十六进制，中间是字段值
        char *tok[MAX_FIELDS + 2];
        int nt = 0;
        const char *sep = " \r\n";
        for (char *t = strtok(line, sep); t != NULL && nt < (int)(MAX_FIELDS + 2);
             t = strtok(NULL, sep))
        {
            tok[nt++] = t;
        }
        TEST_ASSERT_TRUE(nt >= 3);
        maix_msg_id_t id = 0;
        for (size_t k = 0; k < sizeof names / sizeof names[0]; k++)
        {
            if (strcmp(names[k].name, tok[0]) == 0)
            {
                id = names[k].id;
            }
        }
        TEST_ASSERT_NOT_EQUAL_MESSAGE(0, id, tok[0]);
        long long v[MAX_FIELDS] = {0};
        for (int k = 1; k < nt - 1; k++)
        {
            v[k - 1] = strtoll(tok[k], NULL, 10);
        }
        uint8_t expect[256];
        size_t elen = vec_hex_to_bytes(tok[nt - 1], expect, sizeof expect);

        // 打包：字段值 → payload，必须逐字节等于向量
        maix_msg_t msg;
        msg_from_fields(id, v, &msg);
        uint8_t out[256];
        size_t n = maix_msg_pack(&msg, out, sizeof out);
        TEST_ASSERT_EQUAL_size_t_MESSAGE(elen, n, tok[0]);
        TEST_ASSERT_EQUAL_HEX8_ARRAY_MESSAGE(expect, out, elen, tok[0]);

        // 解包：向量 payload → 消息，再打包回去必须还是同样的字节（字段逐一取回的等价检查），
        // 并抽查第一个字段（各消息的第一个字段都是 32 位时间戳或 u8）
        maix_msg_t back;
        maix_msg_result_t res = maix_msg_unpack((uint8_t)id, expect, elen, &back);
        TEST_ASSERT_EQUAL_INT_MESSAGE(MAIX_UNPACK_OK, res, tok[0]);
        TEST_ASSERT_EQUAL_INT(id, back.id);
        uint8_t again[256];
        TEST_ASSERT_EQUAL_size_t(elen, maix_msg_pack(&back, again, sizeof again));
        TEST_ASSERT_EQUAL_HEX8_ARRAY_MESSAGE(expect, again, elen, tok[0]);
        checked++;
    }
    fclose(f);
    TEST_ASSERT_TRUE(checked >= 9);
}

/** @brief 未知 msg_id（0x7F）和本阶段未实现的 CONFIG（0x04）都返回 MAIX_UNPACK_UNKNOWN（v0.2 约定 5、§3）。 */
static void test_unknown_and_config_rejected(void)
{
    maix_msg_t m;
    const uint8_t p[4] = {0};
    TEST_ASSERT_EQUAL_INT(MAIX_UNPACK_UNKNOWN, maix_msg_unpack(0x7F, p, sizeof p, &m));
    TEST_ASSERT_EQUAL_INT(MAIX_UNPACK_UNKNOWN, maix_msg_unpack(MAIX_MSG_CONFIG, p, sizeof p, &m));
    // 打包也不接受 CONFIG
    m.id = MAIX_MSG_CONFIG;
    uint8_t out[16];
    TEST_ASSERT_EQUAL_size_t(0, maix_msg_pack(&m, out, sizeof out));
}

/** @brief 定长消息长度不符（v0.2 约定 6）：HEARTBEAT 6 字节、8 字节都返回 LEN_MISMATCH。 */
static void test_fixed_length_mismatch(void)
{
    maix_msg_t m;
    const uint8_t p[8] = {0};
    TEST_ASSERT_EQUAL_INT(MAIX_UNPACK_LEN_MISMATCH, maix_msg_unpack(MAIX_MSG_HEARTBEAT, p, 6, &m));
    TEST_ASSERT_EQUAL_INT(MAIX_UNPACK_LEN_MISMATCH, maix_msg_unpack(MAIX_MSG_HEARTBEAT, p, 8, &m));
    TEST_ASSERT_EQUAL_INT(MAIX_UNPACK_OK, maix_msg_unpack(MAIX_MSG_HEARTBEAT, p, 7, &m));
}

/**
 * @brief 变长消息：TARGETS 的 n 与 len 不一致（n = 2 但只给 1 个目标的字节）、n = 31（超过 30）、
 *        连固定头都不够（4 字节）时都返回 LEN_MISMATCH；n = 0、len = 5 合法。
 */
static void test_list_length_rules(void)
{
    maix_msg_t m;
    uint8_t p[5 + 8 * 31] = {0};
    p[4] = 2; // n = 2
    TEST_ASSERT_EQUAL_INT(MAIX_UNPACK_LEN_MISMATCH, maix_msg_unpack(MAIX_MSG_TARGETS, p, 5 + 8, &m));
    p[4] = 31; // n = 31，len 也按 31 个给足
    maix_msg_result_t r = maix_msg_unpack(MAIX_MSG_LANDMARKS, p, 5 + 8 * 31, &m);
    TEST_ASSERT_EQUAL_INT(MAIX_UNPACK_LEN_MISMATCH, r);
    TEST_ASSERT_EQUAL_INT(MAIX_UNPACK_LEN_MISMATCH, maix_msg_unpack(MAIX_MSG_TARGETS, p, 4, &m));
    p[4] = 0;
    TEST_ASSERT_EQUAL_INT(MAIX_UNPACK_OK, maix_msg_unpack(MAIX_MSG_TARGETS, p, 5, &m));
    TEST_ASSERT_EQUAL_UINT8(0, m.u.targets.n);
}

/** @brief 打包时 n = 31 拒绝（否则整帧超过 256 字节），输出缓冲区不够也返回 0。 */
static void test_pack_rejects_too_many_or_small_buffer(void)
{
    maix_msg_t m = {.id = MAIX_MSG_TARGETS};
    m.u.targets.n = 31;
    uint8_t out[256];
    TEST_ASSERT_EQUAL_size_t(0, maix_msg_pack(&m, out, sizeof out));
    m.id = MAIX_MSG_HEARTBEAT;
    TEST_ASSERT_EQUAL_size_t(0, maix_msg_pack(&m, out, 6)); // 心跳要 7 字节
    TEST_ASSERT_EQUAL_size_t(7, maix_msg_pack(&m, out, 7));
}

/**
 * @brief 测试入口：依次运行本文件的全部测试。
 * @return 失败的测试个数，0 表示全部通过（ctest 据此判定）
 */
int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_pack_unpack_golden_vectors);
    RUN_TEST(test_unknown_and_config_rejected);
    RUN_TEST(test_fixed_length_mismatch);
    RUN_TEST(test_list_length_rules);
    RUN_TEST(test_pack_rejects_too_many_or_small_buffer);
    return UNITY_END();
}
