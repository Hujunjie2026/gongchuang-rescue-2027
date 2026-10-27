/**
 * @file match_lock.h
 * @brief 比赛模式锁：一键启动（KEY0）的消抖判定，以及「比赛模式下拒绝人工控制」的命令把关。模块前缀 match_。
 *
 * 纯 C 模块，不依赖 HAL 和 FreeRTOS，可在电脑上测试（tests/test_match_lock.c）。
 * 运行时的实例、按键采样和进入比赛模式时的动作在 app/safety_task.c。
 *
 * 依据：
 *   - 术语 MODE_DEBUG / MODE_MATCH：CONTEXT.md「比赛与场地」。
 *   - 赛题：一键启动一次；启动后再触碰作品或笔记本 → 本轮结束；不能以任何方式遥控
 *     （Docs/rules/summary.md §3；运行文件第 14 页，ADR-0007）。
 *   - 一键启动按键 KEY0 = PB9，按下接 GND，GPIO 轮询 ≥ 1 kHz、软件消抖（Docs/hardware/pinmap.md 外设表）。
 *   - nRF 消息分区：0x20–0x2F 为控制和调参，比赛模式一律丢弃（Docs/protocols/nrf-link.md §3）。
 *
 * 一键启动的判定（每 1 ms 采样一次 KEY0）：
 *   WAIT_ARM ──松开持续 MATCH_KEY_ARM_MS──► ARMED ──按下持续 MATCH_KEY_PRESS_MS──► PRESSED
 *   PRESSED ──松开持续 MATCH_KEY_RELEASE_MS──► 进入 MODE_MATCH（之后不再看按键，直到复位）
 *   - 上电后必须先看到按键稳定松开才「上膛」：按键卡住或上电时正按着，都不会误启动。
 *   - 在**松开**时启动而不是按下时：启动那一刻手指已经离开车身，不违反「启动后不得触碰作品」。
 *   - 每一段都要求电平连续保持，期间任何一次反向读数都让这一段的计时从 0 重来，以此滤掉触点抖动。
 *   - MODE_MATCH 只能由复位退出，没有任何软件路径回到 MODE_DEBUG。
 */
#ifndef MATCH_LOCK_H
#define MATCH_LOCK_H

#include <stdbool.h>
#include <stdint.h>

/** 上电后按键要连续松开多久才上膛（ms = 采样次数）。
 *  取 200 ms：远大于触点抖动，又短到上电后几乎立刻就能按 */
#define MATCH_KEY_ARM_MS 200u
/** 按下要连续保持多久才算一次有效按压（ms）。轻触开关的抖动一般在 10 ms 以内（常见经验值，
 *  板载按键没有规格书，待核实），取 30 ms 留 3 倍余量，同时人手的正常按压（> 80 ms）一定满足 */
#define MATCH_KEY_PRESS_MS 30u
/** 有效按压后，松开要连续保持多久才启动（ms）；取值理由同 MATCH_KEY_PRESS_MS */
#define MATCH_KEY_RELEASE_MS 30u

/** 运行模式（CONTEXT.md） */
typedef enum
{
    MODE_DEBUG = 0, /**< 调试模式：上电默认，允许遥控、调参、台架命令 */
    MODE_MATCH = 1, /**< 比赛模式：一键启动之后，只允许遥测和只读查询，直到复位 */
} run_mode_t;

/** 一键启动按键的判定阶段（见文件头的状态图） */
typedef enum
{
    MATCH_KEY_WAIT_ARM = 0, /**< 等按键稳定松开 */
    MATCH_KEY_ARMED,        /**< 已上膛，等一次有效按压 */
    MATCH_KEY_PRESSED,      /**< 有效按压中，等稳定松开 */
} match_key_stage_t;

/** 比赛模式锁的状态；调用方分配，只通过下面的函数访问 */
typedef struct
{
    run_mode_t mode;         /**< 当前模式 */
    match_key_stage_t stage; /**< 按键判定阶段；mode == MODE_MATCH 后不再变化 */
    uint32_t stable_ms;      /**< 本阶段期待的电平已经连续保持了多少 ms */
} match_lock_t;

/**
 * @brief 初始化为调试模式、按键未上膛。
 * @param m 状态
 *
 * 可重入（只改 *m）。上电时调用一次。
 */
void match_lock_init(match_lock_t *m);

/**
 * @brief 喂一次按键采样，推进一键启动的判定。
 * @param m       状态
 * @param pressed 本次采样按键是否按下（KEY0 读到低电平）
 * @return 本次采样导致进入 MODE_MATCH 时返回 true（只会返回一次 true），其余情况返回 false
 *
 * 必须每 1 ms 调用一次：各阈值以采样次数计，按 1 次 = 1 ms 换算。
 * 可重入（只改 *m）；同一个 *m 只能有一个调用者。已经是 MODE_MATCH 时直接返回 false。
 */
bool match_lock_key_sample(match_lock_t *m, bool pressed);

/**
 * @brief 不经按键直接进入比赛模式（台架测试比赛模式锁用；比赛时只用 KEY0）。
 * @param m 状态
 * @return 本次调用导致进入 MODE_MATCH 时返回 true；已经是 MODE_MATCH 时返回 false
 *
 * 只能让锁变得更严，不存在反方向的函数。可重入（只改 *m）；同一个 *m 只能有一个调用者。
 */
bool match_lock_force(match_lock_t *m);

/**
 * @brief 命令行（USART1）命令的把关：比赛模式下只放行只读命令。
 * @param mode 当前模式
 * @param argc 参数个数（含命令名），≥ 1
 * @param argv 参数，argv[0] 是命令名
 * @return 允许执行返回 true
 *
 * 调试模式全部放行（命令本身是否存在、参数是否合法由命令表判断）。
 * 比赛模式按白名单放行：命令名在表中，且参数个数不超过表中给的上限（例如 vlink 只放行不带参数的查询）。
 * 白名单之外一律拒绝（默认拒绝：以后新增的命令忘了登记，也只会被拒绝而不会被放行）。
 * 纯函数，可重入，可在任何上下文调用。
 */
bool match_gate_cli(run_mode_t mode, int argc, char *const argv[]);

/**
 * @brief nRF 上行消息（PC → 车）的把关。
 * @param mode   当前模式
 * @param msg_id 消息编号（Docs/protocols/nrf-link.md §3）
 * @return 允许处理返回 true
 *
 * 调试模式全部放行（未知编号由消息层自己丢弃）。比赛模式只放行不改变车辆行为的 PING，
 * 其余（包括 0x20–0x2F 的控制和调参、未知编号）一律拒绝。纯函数，可重入，可在任何上下文调用。
 */
bool match_gate_nrf(run_mode_t mode, uint8_t msg_id);

#endif /* MATCH_LOCK_H */
