/**
 * @file match_lock.c
 * @brief 比赛模式锁的实现：一键启动消抖状态机和命令把关，接口说明和规则出处见 match_lock.h。
 *
 * 纯 C，不依赖 HAL；行为规格见 tests/test_match_lock.c。
 */
#include "match_lock.h"

#include <stddef.h>
#include <string.h>

#include "nrf_msg.h"

/** 比赛模式下命令行白名单的一项 */
typedef struct
{
    const char *name; /**< 命令名，精确匹配 */
    int max_argc;     /**< 允许的最大 argc（含命令名）；1 = 只放行不带参数的写法 */
} gate_entry_t;

/** 比赛模式下放行的命令：都只读取状态，不驱动执行器、不改配置、不抢别的任务的数据。
 *  不在表里的（motor、stop、led、selftest、uart、reboot、enc……）一律拒绝：
 *  enc 会取走编码器增量（encoder_read_delta 只能有一个读者，比赛中归控制任务），
 *  selftest 会改写 GT-24 的 TX_ADDR 打断无线链路 */
static const gate_entry_t match_cli_allow[] = {
    {"help", 1}, {"ver", 1}, {"uptime", 1}, {"bat", 1}, {"mode", 1}, {"vlink", 1}, {"nrf", 1}, {"i2c", 1}, {"imu", 1}, {"tof", 1}, {"top", 1}, {"wdg", 1}, {"param", 1}, {"hwt", 1},
};

void match_lock_init(match_lock_t *m)
{
    m->mode = MODE_DEBUG;
    m->stage = MATCH_KEY_WAIT_ARM;
    m->stable_ms = 0;
}

/**
 * @brief 进入比赛模式（单向）。
 * @param m 状态
 * @return 本次调用改变了模式返回 true，原本就是比赛模式返回 false
 *
 * 可重入（只改 *m）。
 */
static bool enter_match(match_lock_t *m)
{
    if (m->mode == MODE_MATCH)
    {
        return false;
    }
    m->mode = MODE_MATCH;
    return true;
}

bool match_lock_key_sample(match_lock_t *m, bool pressed)
{
    // 比赛模式是终态：不再看按键，复位才能离开
    if (m->mode == MODE_MATCH)
    {
        return false;
    }

    // 每个阶段等待一种电平：等到了就累计连续时长，读到相反电平就从 0 重来（滤掉触点抖动）
    bool want_pressed = (m->stage == MATCH_KEY_ARMED);
    if (pressed != want_pressed)
    {
        m->stable_ms = 0;
        return false;
    }
    m->stable_ms++;

    // 连续时长够了就进入下一阶段，计时清零
    switch (m->stage)
    {
        case MATCH_KEY_WAIT_ARM:
            // 上电后稳定松开够久才上膛：按键卡死或上电时按着都不会误启动
            if (m->stable_ms >= MATCH_KEY_ARM_MS)
            {
                m->stage = MATCH_KEY_ARMED;
                m->stable_ms = 0;
            }
            return false;
        case MATCH_KEY_ARMED:
            // 一次有效按压；此时还不启动，等手松开
            if (m->stable_ms >= MATCH_KEY_PRESS_MS)
            {
                m->stage = MATCH_KEY_PRESSED;
                m->stable_ms = 0;
            }
            return false;
        case MATCH_KEY_PRESSED:
        default:
            // 稳定松开：手指已离开车身，进入比赛模式
            if (m->stable_ms >= MATCH_KEY_RELEASE_MS)
            {
                return enter_match(m);
            }
            return false;
    }
}

bool match_lock_force(match_lock_t *m)
{
    return enter_match(m);
}

bool match_gate_cli(run_mode_t mode, int argc, char *const argv[])
{
    // 调试模式不拦，是否合法由命令表判断
    if (mode != MODE_MATCH)
    {
        return true;
    }
    // 比赛模式：命令名精确匹配白名单、且参数个数不超过上限才放行；其余默认拒绝
    for (size_t i = 0; i < sizeof match_cli_allow / sizeof match_cli_allow[0]; i++)
    {
        if (strcmp(match_cli_allow[i].name, argv[0]) == 0)
        {
            return argc <= match_cli_allow[i].max_argc;
        }
    }
    return false;
}

bool match_gate_nrf(run_mode_t mode, uint8_t msg_id)
{
    // 调试模式不拦，未知编号由消息层丢弃
    if (mode != MODE_MATCH)
    {
        return true;
    }
    // 比赛模式只放行 PING：它只让车回一条 PONG，不改变车辆的任何行为。
    // 0x20–0x2F（控制和调参）以及其他所有编号都丢弃
    return msg_id == (uint8_t)NRF_MSG_PING;
}
