/**
 * @file nrf_msg.h
 * @brief nRF 无线链路（PC ⇄ 车）的应用层：无线包的长度字节、各消息的打包解包、上行消息的比赛模式把关。
 *        模块前缀 nrf_msg_ / nrf_pkt_ / NRF_MSG_。
 *
 * 纯 C，不依赖 HAL，可在电脑上测试（tests/test_nrf_msg.c）；Python 版本在 Code/Tools/nrf_msg.py。
 * 当前协议见 Docs/protocols/nrf-link.md §2–3。码表保留旧抓包的解释能力；
 * 上行独立按预置启停白名单核验。共享测试向量位于 protocol/vectors/nrf_msgs.txt。
 *
 * 分层：无线包（本文件 nrf_pkt_*）⊃ 帧（与 MaixCAM2 链路相同的帧层 maix_link.h：AA 55 ver id seq len crc16）
 * ⊃ 消息（本文件 nrf_msg_*）。收发器把串口字节流切成 31 字节一包，PC 发来的一帧可能跨包，
 * 所以接收方把每包的有效数据依次喂给帧解析器（maix_rx_feed），不假设一包一帧。
 */
#ifndef NRF_MSG_H
#define NRF_MSG_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "match_lock.h"

/** 无线包固定 32 字节（nrf-link.md §2：收发器只认静态 32 字节包，实测 T7） */
#define NRF_PKT_LEN 32u
/** 每包有效数据最多 31 字节（第 0 字节是长度） */
#define NRF_PKT_DATA_MAX (NRF_PKT_LEN - 1u)
/** 帧层开销 9 字节（maix_link.h MAIX_OVERHEAD）；车发出的每帧都不超过一包，payload 最多 31 − 9 = 22 字节 */
#define NRF_MSG_MAX_PAYLOAD 22u
/** nrf-link.md §3.2：路线台架请求与应答各占一个静态射频包。 */
#define NRF_ROUTE_LEN 22u
#define NRF_PRESET_START 8u /**< 启动固件内置路线，旧协议从未使用此操作码。 */
#define NRF_PRESET_STOP 9u  /**< 停止指定轮号。 */

/** 包含历史字段的编解码编号；无线受理范围由 nrf_msg_accept 单独限定。 */
typedef enum
{
    NRF_MSG_TLM_STATE = 0x10,   /**< 车→PC：模式、比赛已用时间、状态标志、链路计数、电压（v0.3 并入原 TLM_POWER） */
    NRF_MSG_TLM_POSE = 0x11,    /**< 车→PC：位姿（EKF 完成后才发，本批未定义字段） */
    /* 0x12 是 v0.2 的 TLM_POWER，v0.3 并入 TLM_STATE（发包次数减半），编号保留不再使用 */
    NRF_MSG_TLM_SENSORS = 0x13, /**< 车→PC：传感器读数（驱动完成后才发，本批未定义字段） */
    NRF_MSG_PARAM_VALUE = 0x14, /**< 车→PC：对 PARAM_GET / PARAM_SET 的应答（带命令序号） */
    NRF_MSG_CMD_ACK = 0x15,     /**< 车→PC：对控制与订阅命令的确认（带命令序号和被确认的编号） */
    NRF_MSG_PARAM_GET = 0x20,   /**< PC→车：读一个参数（仅调试模式） */
    NRF_MSG_CMD_DRIVE = 0x21,   /**< PC→车：左右轮目标速度（仅调试模式；本批不接执行器） */
    NRF_MSG_CMD_SERVO = 0x22,   /**< PC→车：夹爪角度（仅调试模式；本批不接执行器） */
    NRF_MSG_CMD_MODE = 0x23,    /**< PC→车：切换测试模式（仅调试模式；本批不实现） */
    NRF_MSG_PARAM_SET = 0x24,   /**< PC→车：写一个参数（仅调试模式；本批只应答「未实现」） */
    NRF_MSG_PING = 0x30,        /**< PC→车：旧版测往返时间；当前无线拒绝 */
    NRF_MSG_PONG = 0x31,        /**< 车→PC：对 PING 的应答 */
    NRF_MSG_DIAG_SUB = 0x25, /**< 订阅命令：序号、流掩码、档位 */
    NRF_MSG_CMD_WHEELS = 0x26, /**< 仅调试：左右履带独立占空比与最大运行时长 */
    NRF_MSG_CMD_KEEP = 0x27,   /**< 仅调试：按运动序号续保，不可起动履带 */
    NRF_MSG_ROUTE_REQUEST = 0x28, /**< 两种模式共用的预置启停请求。 */
    NRF_MSG_TLM_ROUTE = 0x1E, /**< 路线阶段、原因及已封存轮号。 */
    NRF_MSG_TLM_DTS = 0x1D, /**< 三向缓存距离，右、左、后。 */
    NRF_MSG_ROUTE_REPLY = 0x1C,   /**< 启停受理结果，回显 op/tag/轮号。 */
    NRF_MSG_DIAG_IMU = 0x16, /**< 六轴样本：时标 µs、加速度 mg、角速度 mdps */
    NRF_MSG_DIAG_TOF_ROW = 0x17, /**< 同次采集的一行：帧序号、行号 0..7、距离 mm */
    NRF_MSG_DIAG_ENC = 0x18, /**< 只读编码器快照：时标 µs、A/B 通道累计计数 */
    NRF_MSG_DIAG_HEALTH = 0x19, /**< 传感器健康：时标 ms、在线位、错误累计、样本年龄 ms */
    NRF_MSG_DIAG_WDG = 0x1a, /**< 任务健康：时标 ms、按枚举顺序的任务年龄 ms */
    NRF_MSG_TLM_HWT101 = 0x1b, /**< 车→PC：HWT101 最近有效的航向和 Z 轴角速度 */
    NRF_MSG_TEST_BURST = 0x32,  /**< 车→PC：吞吐量测试用的满长帧（`nrf burst` 命令触发，仅调试模式） */
} nrf_msg_id_t;

/** TLM_STATE.flags 各位 */
#define NRF_STATE_F_SELFTEST_FAIL 0x01u /**< 最近一次自检有失败项 */
#define NRF_STATE_F_VISION_ONLINE 0x02u /**< MaixCAM2 链路在线（200 ms 内收到过帧） */

/** PARAM_VALUE.status 取值（nrf-link.md §4） */
#define NRF_PARAM_OK 0u           /**< 成功，value 有效 */
#define NRF_PARAM_UNKNOWN 1u      /**< 没有这个参数编号 */
#define NRF_PARAM_READ_ONLY 2u    /**< 参数只读（PARAM_SET 时） */
#define NRF_PARAM_NOT_IMPL 3u     /**< 功能未实现 */
#define NRF_PARAM_OUT_OF_RANGE 4u /**< PARAM_SET 的值超出范围，没改 */

/** CMD_ACK.status 取值 */
#define NRF_ACK_OK 0u             /**< 已执行 */
#define NRF_ACK_OUT_OF_RANGE 4u   /**< 命令参数超出范围（订阅掩码、档位或履带指令参数） */
#define NRF_ACK_NOT_IMPL 3u       /**< 已收到并计数，但本批没有接执行器（CMD_DRIVE / SERVO / MODE） */

/** TLM_STATE（0x10），22 字节，正好一包（v0.3：并入 vbat_mv / v5_mv，加 cmd_exec） */
typedef struct
{
    uint32_t t_ms;       /**< 上电以来的时间，ms */
    uint8_t mode;        /**< 0 调试 / 1 比赛（run_mode_t） */
    uint32_t match_ms;   /**< 一键启动以来的时间，ms；调试模式为 0 */
    uint8_t flags;       /**< NRF_STATE_F_* */
    uint16_t rx_frames;  /**< 车收到的好帧数（回绕） */
    uint16_t rx_denied;  /**< 比赛模式下被丢弃的上行消息数（回绕） */
    uint16_t tx_fail;    /**< 车发送失败（没收到 ACK）的包数（回绕） */
    uint16_t vbat_mv;    /**< 电池电压，mV（D157B 分压，devices/battery.h）；读失败为 0 */
    uint16_t v5_mv;      /**< 5 V 电压，mV；还没有测量通道，固定 0 */
    uint16_t cmd_exec;   /**< 工作任务返回成功的请求计数（不含空口缓存重发，回绕） */
} nrf_tlm_state_t;

/** PING（0x30），6 字节 */
typedef struct
{
    uint16_t seq;  /**< PC 自编的序号 */
    uint32_t pc_us; /**< PC 发出时刻（PC 时钟，车原样带回） */
} nrf_ping_t;

/** PONG（0x31），10 字节 */
typedef struct
{
    uint16_t seq;   /**< 原样带回 */
    uint32_t pc_us; /**< 原样带回 */
    uint32_t mcu_us; /**< 车回应时刻（TIM2 µs） */
} nrf_pong_t;

/** PARAM_GET（0x20），4 字节 */
typedef struct
{
    uint16_t seq; /**< 命令序号（PC 编，重发时不变） */
    uint16_t id;  /**< 参数编号（nrf-link.md §4） */
} nrf_param_get_t;

/** PARAM_SET（0x24），8 字节 */
typedef struct
{
    uint16_t seq;  /**< 命令序号 */
    uint16_t id;   /**< 参数编号 */
    int32_t value; /**< 新值（单位见参数表） */
} nrf_param_set_t;

/** PARAM_VALUE（0x14），9 字节 */
typedef struct
{
    uint16_t seq;   /**< 对应命令的序号（原样带回） */
    uint16_t id;    /**< 参数编号 */
    uint8_t status; /**< NRF_PARAM_* */
    int32_t value;  /**< 当前值；status ≠ OK 时为 0 */
} nrf_param_value_t;

/** CMD_DRIVE（0x21），6 字节 */
typedef struct
{
    uint16_t seq;       /**< 命令序号 */
    int16_t left_mm_s;  /**< 左轮目标速度，mm/s */
    int16_t right_mm_s; /**< 右轮目标速度，mm/s */
} nrf_cmd_drive_t;

/** CMD_WHEELS（0x26），8 字节。正值沿整车前进方向；三项动作参数全零表示停车。 */
typedef struct
{
    uint16_t seq;           /**< 命令序号，也是续保的目标运动序号 */
    int16_t left_permille;  /**< 左履带（B）占空比，−300..300 ‰ */
    int16_t right_permille; /**< 右履带（A）占空比，−300..300 ‰ */
    uint16_t duration_ms;   /**< 从开始到撤去驱动的最长期限，1..65535 ms；停车为 0 */
} nrf_cmd_wheels_t;

/** CMD_KEEP（0x27），4 字节。续保只引用原始动作，不能覆盖该动作的占空比或最终期限。 */
typedef struct
{
    uint16_t seq;        /**< 这条续保命令的确认序号 */
    uint16_t motion_seq; /**< 被续保的 CMD_WHEELS 的 seq */
} nrf_cmd_keep_t;

/** CMD_SERVO（0x22），4 字节 */
typedef struct
{
    uint16_t seq;       /**< 命令序号 */
    int16_t angle_cdeg; /**< 夹爪角度，0.01° */
} nrf_cmd_servo_t;

/** CMD_MODE（0x23），3 字节 */
typedef struct
{
    uint16_t seq;      /**< 命令序号 */
    uint8_t test_mode; /**< 测试模式编号（本批未定义） */
} nrf_cmd_mode_t;

/** CMD_ACK（0x15），4 字节 */
typedef struct
{
    uint16_t seq;   /**< 对应命令的序号（原样带回） */
    uint8_t msg_id; /**< 对应命令的编号 */
    uint8_t status; /**< NRF_ACK_* */
} nrf_cmd_ack_t;

/** TEST_BURST（0x32），22 字节：idx、mcu_us 之后补 14 个 0，凑满一包 */
typedef struct
{
    uint32_t idx;    /**< 本次测试内的编号，从 0 起 */
    uint32_t mcu_us; /**< 发出时刻 */
} nrf_test_burst_t;

/** 订阅命令：序号、流掩码、档位；线长 4 字节，布局由编解码器显式决定。 */
typedef struct
{
    uint16_t seq; /**< PC 命令序号 */
    uint8_t mask; /**< 数据流掩码 */
    uint8_t profile; /**< 采样档位 */
} nrf_diag_sub_t;

/** 六轴样本：时标 µs、加速度 mg、角速度 mdps；线长 22 字节，布局由编解码器显式决定。 */
typedef struct
{
    uint32_t t_us; /**< 采样时刻（µs） */
    int16_t acc_mg[3]; /**< XYZ 加速度（mg） */
    int32_t gyr_mdps[3]; /**< XYZ 角速度（mdps） */
} nrf_diag_imu_t;

/** 同次采集的一行：帧序号、行号 0..7、距离 mm；线长 21 字节，布局由编解码器显式决定。 */
typedef struct
{
    uint32_t frame_seq; /**< 8×8 原始帧序号 */
    uint8_t row; /**< 行号 0..7 */
    uint16_t mm[8]; /**< 该行八个原始距离（mm） */
} nrf_diag_tof_row_t;

/** 只读编码器快照：时标 µs、A/B 通道累计计数；线长 12 字节，布局由编解码器显式决定。 */
typedef struct
{
    uint32_t t_us; /**< 采样时刻（µs） */
    int32_t count_a; /**< 电机 A 通道累计脉冲数 */
    int32_t count_b; /**< 电机 B 通道累计脉冲数 */
} nrf_diag_enc_t;

/** 传感器健康：时标 ms、在线位、错误累计、样本年龄 ms；线长 17 字节，布局由编解码器显式决定。 */
typedef struct
{
    uint32_t t_ms; /**< 诊断时刻（ms） */
    uint8_t online; /**< bit0 IMU、bit1 ToF 在线 */
    uint32_t imu_errors; /**< IMU 读取错误次数 */
    uint32_t tof_errors; /**< ToF 读取错误次数 */
    uint16_t imu_age_ms; /**< IMU 样本年龄（ms）；65535 离线/无样本，其他值最多 65534 */
    uint16_t tof_age_ms; /**< ToF 样本年龄（ms）；65535 离线/无样本，其他值最多 65534 */
} nrf_diag_health_t;

/** v0.4 任务年龄数组长度；与板端 WDG_TASK_COUNT 做静态核对。 */
#define NRF_DIAG_WDG_SLOTS 6u

/** 任务健康：时标 ms、按枚举顺序的任务年龄 ms；线长 16 字节，布局由编解码器显式决定。 */
typedef struct
{
    uint32_t t_ms; /**< 诊断时刻（ms） */
    uint16_t ages_ms[NRF_DIAG_WDG_SLOTS]; /**< 任务年龄（ms），65535 未监视；监视中最多 65534 */
} nrf_diag_wdg_t;

/** HWT101 主动遥测：独立于 BMI323，只发布两种数据均新鲜的样本。 */
typedef struct
{
    uint32_t sample_ms; /**< 主控接收有效样本的时间戳（ms，可回绕） */
    int16_t yaw_cdeg;   /**< 航向角（0.01°，范围 ±180°） */
    int32_t wz_mdps;    /**< Z 轴角速度（0.001°/s，范围 ±2000°/s） */
} nrf_hwt101_t;

/** 一条消息：编号 + 内容 */
typedef struct
{
    uint8_t id; /**< nrf_msg_id_t */
    union
    {
        nrf_tlm_state_t tlm_state;
        nrf_cmd_ack_t cmd_ack;
        nrf_ping_t ping;
        nrf_pong_t pong;
        nrf_param_get_t param_get;
        nrf_param_set_t param_set;
        nrf_param_value_t param_value;
        nrf_cmd_drive_t cmd_drive;
        nrf_cmd_wheels_t cmd_wheels;
        nrf_cmd_keep_t cmd_keep;
        nrf_cmd_servo_t cmd_servo;
        nrf_cmd_mode_t cmd_mode;
        nrf_diag_sub_t diag_sub;
        nrf_diag_imu_t diag_imu;
        nrf_diag_tof_row_t diag_tof_row;
        nrf_diag_enc_t diag_enc;
        nrf_diag_health_t diag_health;
        nrf_diag_wdg_t diag_wdg;
        struct {
            uint32_t t_ms; /**< 快照时间，ms。 */
            uint16_t mm[3]; /**< 右、左、后，mm；65535 表示无有效距离。 */
        } dts;
        struct {
            uint32_t t_ms, run_id, archive_id; /**< 快照时间 ms、本轮和待归档轮号（0 表示无）。 */
            uint8_t phase, reason, flags, archive_flags; /**< §3.1 的阶段、原因及实际执行/部分记录标志。 */
            uint8_t media_state; /**< 记录服务报告的 TF 卡状态，见 §3.1。 */
        } route_status;
        nrf_hwt101_t hwt101;
        uint8_t route[NRF_ROUTE_LEN]; /**< 与路线任务交换的固定小端线路字节，布局见 §3.2。 */
        nrf_test_burst_t test_burst;
    } u;
} nrf_msg_t;

/** telemetry 独占。每个在途事务保存 op、tag、轮号；op 为零时该窗口空闲。 */
typedef struct
{
    uint32_t cancelled_through; /**< 本次启动期间已收到 INVALID 的最大启动轮号。 */
    uint8_t start[6], stop[6];  /**< 两路独立关联回执，终态可按任意顺序到达。 */
    uint8_t reply[NRF_ROUTE_LEN]; /**< 最近成功的 START 回执，零初始化时没有缓存。 */
} nrf_route_exchange_t;

/** @brief 两个窗口任一等待执行结果时返回 true。仅 telemetry 任务调用。 */
bool nrf_route_pending(const nrf_route_exchange_t *exchange);

/** @brief 处理两种模式的启停请求，验证 22 字节请求后按事务身份合并重传。仅 telemetry 串行调用。
 * @param exchange 当前窗口；@param request 线路请求；@param enqueue 非阻塞入队函数。
 * @param reply 可写 22 字节；@return true 表示立即发送 reply，否则等已入队的任务完成。
 */
bool nrf_route_receive(nrf_route_exchange_t *exchange, const uint8_t request[NRF_ROUTE_LEN],
                       bool (*enqueue)(const uint8_t *), uint8_t reply[NRF_ROUTE_LEN]);

/** @brief 完成相应操作的在途请求，在射频发送之前记下结果；BUSY 留给相同请求稍后再试。
 * @return true 表示完成当前请求，false 表示过时或不匹配的回执。
 * @param exchange 已有在途请求的窗口；@param reply 从同一工作任务取得的 22 字节结果。仅 telemetry 调用。
 */
bool nrf_route_complete(nrf_route_exchange_t *exchange, const uint8_t reply[NRF_ROUTE_LEN]);

/** nrf_msg_accept() 的结论 */
typedef enum
{
    NRF_RX_OK = 0,   /**< 合法的上行消息，*out 已填好，可以处理 */
    NRF_RX_DENIED,   /**< 启停白名单拒绝，不执行业务 */
    NRF_RX_BAD_LEN,  /**< payload 长度与定义不符 */
} nrf_rx_verdict_t;

/**
 * @brief 把消息打包成 payload（小端，字段顺序同 nrf-link.md §3）。
 * @param m   消息
 * @param out 输出缓冲区
 * @param cap 容量
 * @return payload 字节数；未定义的编号或 cap 不够返回 0
 *
 * 纯函数，可重入。
 */
size_t nrf_msg_pack(const nrf_msg_t *m, uint8_t *out, size_t cap);

/**
 * @brief 按编号解包 payload。
 * @param id  消息编号
 * @param p   payload
 * @param n   payload 字节数，必须正好等于该消息的定义长度
 * @param out 输出
 * @return 成功返回 true；未定义的编号或长度不符返回 false
 *
 * 纯函数，可重入。
 */
bool nrf_msg_unpack(uint8_t id, const uint8_t *p, size_t n, nrf_msg_t *out);

/**
 * @brief 上行消息（PC → 车）的唯一入口：先按模式把关，再解包。
 * @param mode 当前运行模式
 * @param id   消息编号
 * @param p    payload
 * @param n    payload 字节数
 * @param out  输出（只在返回 NRF_RX_OK 时有效）
 * @return 见 nrf_rx_verdict_t
 *
 * 开发与比赛仅接受预置启停。START 轮号非零，STOP 允许 0；两者保留位全零。
 * 纯函数，可重入。
 */
nrf_rx_verdict_t nrf_msg_accept(run_mode_t mode, uint8_t id, const uint8_t *p, size_t n,
                                nrf_msg_t *out);

/**
 * @brief 把 1..31 字节有效数据装进一个 32 字节无线包：第 0 字节 = 长度，其余补 0。
 * @param data 有效数据
 * @param n    字节数 1..NRF_PKT_DATA_MAX
 * @param pkt  输出，NRF_PKT_LEN 字节
 * @return NRF_PKT_LEN；n 不合法返回 0
 *
 * 纯函数，可重入。
 */
size_t nrf_pkt_build(const uint8_t *data, size_t n, uint8_t pkt[NRF_PKT_LEN]);

/**
 * @brief 取出无线包里的有效数据。
 * @param pkt  NRF_PKT_LEN 字节的无线包
 * @param data 输出：指向 pkt 内有效数据的开头
 * @return 有效数据字节数 1..31；长度字节为 0 或 > 31（包坏了或不是收发器发来的）返回 0
 *
 * 纯函数，可重入。
 */
size_t nrf_pkt_data(const uint8_t pkt[NRF_PKT_LEN], const uint8_t **data);

#endif /* NRF_MSG_H */
