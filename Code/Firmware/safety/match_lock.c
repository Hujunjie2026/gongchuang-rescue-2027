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

/** 比赛模式下放行状态查询与有线停车归档，不驱动执行器、不改运动配置。
 *  不在表里的（motor、stop、led、selftest、uart、reboot、enc……）一律拒绝：
 *  enc 会取走编码器增量（encoder_read_delta 只能有一个读者，比赛中归控制任务），
 *  selftest 会改写 GT-24 的 TX_ADDR 打断无线链路 */
static const gate_entry_t match_cli_allow[] = {
    {"archive", 8}, /* 有线停车维护；COMMIT 含介质、64 位长度、CRC 和从原件复算的内容凭据。 */
    {"dts", 1},
    {"help", 1}, {"ver", 1}, {"uptime", 1}, {"bat", 1}, {"mode", 1}, {"vlink", 1}, {"nrf", 1}, {"i2c", 1}, {"imu", 1}, {"tof", 1}, {"top", 1}, {"wdg", 1}, {"param", 1}, {"hwt", 1},
};

void match_lock_init(match_lock_t *m)
{
    m->mode = MODE_DEBUG;
    m->stage = MATCH_KEY_WAIT_ARM;
    m->stable_ms = 0;
    m->stop_held = false;
    m->stop_release_ms = 0;
}

bool match_lock_stop_sample(match_lock_t *m, bool pressed)
{
    if (pressed)
    {
        // 首个低电平就禁止启动；丢弃与 STOP 重叠的半次 KEY0 按压。
        m->stop_held = true;
        m->stop_release_ms = 0;
        m->stage = MATCH_KEY_WAIT_ARM;
        m->stable_ms = 0;
    }
    else if (m->stop_held && ++m->stop_release_ms >= MATCH_KEY_RELEASE_MS)
    {
        // 松手必须连续稳定，触点反弹不能制造短暂的可启动窗口。
        m->stop_held = false;
    }
    return m->stop_held;
}

bool match_lock_key_sample(match_lock_t *m, bool pressed)
{
    // KEY1 优先，松开后 KEY0 须重新上膛。
    if (m->stop_held)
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
            // 稳定松开：手指已离开车身，进入比赛模式
            if (m->stable_ms >= MATCH_KEY_RELEASE_MS)
            {
                m->mode = MODE_MATCH;
                m->stage = MATCH_KEY_ARMED;
                m->stable_ms = 0;
                return true;
            }
            return false;
        default:
            // 未知阶段不能算有效按压；重新等待上膛，不启动。
            m->stage = MATCH_KEY_WAIT_ARM;
            m->stable_ms = 0;
            return false;
    }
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
