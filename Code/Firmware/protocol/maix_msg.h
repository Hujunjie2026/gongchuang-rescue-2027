/**
 * @file maix_msg.h
 * @brief MaixCAM2 ⇄ STM32 链路的消息层：各消息 payload 与结构体之间的打包、解包。模块前缀 maix_msg_。
 *
 * 纯 C，不依赖 HAL，可在电脑上测试（tests/test_maix_msg.c）；Python 版本在 Code/Vision/link/maix_msg.py。
 * 依据：Docs/protocols/maixcam-stm32.md v0.2 §3（字段、单位、长度）与 §2 v0.2 约定 5–7
 * （未知 msg_id、长度不符的处理；字段按表顺序紧密排列、小端）。
 * 金标准向量：protocol/vectors/maix_msgs.txt（gen_maix_vectors.py 按协议表独立生成，C 与 Python 共用）。
 *
 * 接口刻意只有两个函数：一个带类型标签的联合体 + pack/unpack，新增消息时调用方不用学新函数名。
 */
#ifndef MAIX_MSG_H
#define MAIX_MSG_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/** 消息类型（协议 §3）：0x0x 为 STM32 → MaixCAM2，0x8x 为 MaixCAM2 → STM32 */
typedef enum
{
    MAIX_MSG_HEARTBEAT = 0x01,      /**< STM32 心跳，10 Hz */
    MAIX_MSG_TIME_SYNC_REQ = 0x02,  /**< 时间同步请求，1 Hz */
    MAIX_MSG_POSE = 0x03,           /**< 位姿（场地坐标系），50 Hz */
    MAIX_MSG_CONFIG = 0x04,         /**< 视觉参数：v0.2 约定 payload 未定义，本阶段不实现 */
    MAIX_MSG_STATUS = 0x81,         /**< 视觉状态，10 Hz */
    MAIX_MSG_TIME_SYNC_RESP = 0x82, /**< 时间同步应答 */
    MAIX_MSG_TARGETS = 0x83,        /**< 目标列表 */
    MAIX_MSG_OPPONENT = 0x84,       /**< 对手车 */
    MAIX_MSG_LANDMARKS = 0x85,      /**< 地标 */
    MAIX_MSG_CLAW_CHECK = 0x86,     /**< 爪内与车前核验（UVC 相机） */
} maix_msg_id_t;

/** TARGETS、LANDMARKS 每帧最多条目数：(247 − 5) / 8 = 30（协议 v0.2 §3） */
#define MAIX_MAX_ITEMS 30u

/** HEARTBEAT：共 7 字节 */
typedef struct
{
    uint32_t mcu_us;    /**< STM32 时间戳，µs */
    uint8_t mode;       /**< 0 调试 / 1 比赛 / 2 结束 */
    uint8_t side;       /**< 0 红 / 1 蓝 */
    uint8_t start_zone; /**< 出发区 1–4 */
} maix_heartbeat_t;

/** TIME_SYNC_REQ：共 4 字节 */
typedef struct
{
    uint32_t mcu_us; /**< STM32 发出请求的时刻，µs */
} maix_time_sync_req_t;

/** POSE：共 10 字节，场地坐标系 */
typedef struct
{
    uint32_t mcu_us; /**< 位姿对应的 STM32 时刻，µs */
    int16_t x;       /**< mm */
    int16_t y;       /**< mm */
    int16_t theta;   /**< 0.01°，(−18000, 18000]，逆时针为正 */
} maix_pose_t;

/** STATUS：共 6 字节 */
typedef struct
{
    uint8_t cam_main_ok;  /**< 主相机正常 = 1 */
    uint8_t cam_front_ok; /**< 补盲相机正常 = 1 */
    uint8_t fps_main;     /**< 主相机帧率，帧/s */
    uint8_t fps_front;    /**< 补盲相机帧率，帧/s */
    uint16_t err_flags;   /**< 保留，发送方填 0（v0.2） */
} maix_status_t;

/** TIME_SYNC_RESP：共 8 字节 */
typedef struct
{
    uint32_t mcu_us; /**< 原样返回请求里的 mcu_us */
    uint32_t cam_us; /**< MaixCAM2 收到请求时刻的本地时钟，µs（v0.2 约定） */
} maix_time_sync_resp_t;

/** TARGETS 的一个目标（8 字节），车体坐标系 */
typedef struct
{
    /** 类别：0 普通物资 / 1 核心物资 / 2 伤员 / 3 危险目标 / 4 对手车 / 255 无法识别 */
    uint8_t cls;
    uint8_t track_id; /**< 跟踪编号 */
    int16_t x;        /**< mm */
    int16_t y;        /**< mm */
    uint8_t conf;     /**< 置信度 0–255 */
    uint8_t flags;    /**< 保留，发送方填 0（v0.2） */
} maix_target_t;

/** TARGETS：共 5 + 8n 字节 */
typedef struct
{
    uint32_t cam_us;                     /**< 曝光时刻，相机时钟 µs */
    uint8_t n;                           /**< 目标数 0..MAIX_MAX_ITEMS */
    maix_target_t items[MAIX_MAX_ITEMS]; /**< 前 n 个有效 */
} maix_targets_t;

/** OPPONENT：共 16 字节，车体坐标系 */
typedef struct
{
    uint32_t cam_us;  /**< 曝光时刻，相机时钟 µs */
    uint8_t valid;    /**< 1 = 看到了对手 */
    int16_t x;        /**< mm */
    int16_t y;        /**< mm */
    int16_t vx;       /**< mm/s */
    int16_t vy;       /**< mm/s */
    int16_t heading;  /**< 0.01°，逆时针为正 */
    uint8_t conf;     /**< 置信度 0–255 */
} maix_opponent_t;

/** LANDMARKS 的一个地标（8 字节），车体坐标系 */
typedef struct
{
    uint8_t type;  /**< 0 围栏底线 / 1 场地角点 / 2 紫色围栏 / 3 出发区 / 4 安全区中心（v0.2） */
    int16_t x;     /**< mm */
    int16_t y;     /**< mm */
    int16_t angle; /**< 0.01°，逆时针为正 */
    uint8_t conf;  /**< 置信度 0–255 */
} maix_landmark_t;

/** LANDMARKS：共 5 + 8n 字节 */
typedef struct
{
    uint32_t cam_us;                       /**< 曝光时刻，相机时钟 µs */
    uint8_t n;                             /**< 地标数 0..MAIX_MAX_ITEMS */
    maix_landmark_t items[MAIX_MAX_ITEMS]; /**< 前 n 个有效 */
} maix_landmarks_t;

/** CLAW_CHECK：共 12 字节 */
typedef struct
{
    uint32_t cam_us;    /**< 曝光时刻，相机时钟 µs */
    uint8_t n_supply;   /**< 爪内普通物资数 */
    uint8_t n_core;     /**< 爪内核心物资数 */
    uint8_t n_casualty; /**< 爪内伤员数 */
    uint8_t n_danger;   /**< 爪内危险目标数 */
    uint8_t n_unknown;  /**< 爪内无法识别数 */
    uint8_t ahead;      /**< bit0 前方减速带，bit1 前方斜坡 */
    int16_t ahead_dist; /**< 到前方减速带/斜坡的距离，mm；ahead 为 0 时填 0 */
} maix_claw_check_t;

/** 带类型标签的消息：id 决定 u 里哪个成员有效 */
typedef struct
{
    maix_msg_id_t id; /**< 消息类型 */
    union
    {
        maix_heartbeat_t heartbeat;
        maix_time_sync_req_t time_sync_req;
        maix_pose_t pose;
        maix_status_t status;
        maix_time_sync_resp_t time_sync_resp;
        maix_targets_t targets;
        maix_opponent_t opponent;
        maix_landmarks_t landmarks;
        maix_claw_check_t claw_check;
    } u;
} maix_msg_t;

/** maix_msg_unpack() 的结果 */
typedef enum
{
    MAIX_UNPACK_OK = 0,       /**< 解包成功 */
    /** 不认识（或本阶段未实现，如 CONFIG）的 msg_id（v0.2 约定 5：计数后丢弃） */
    MAIX_UNPACK_UNKNOWN,
    MAIX_UNPACK_LEN_MISMATCH, /**< payload 长度与消息定义不符（v0.2 约定 6：计数后丢弃） */
} maix_msg_result_t;

/**
 * @brief 把消息打包成 payload。
 * @param msg 消息（id 与对应成员已填好；TARGETS/LANDMARKS 的 n 不得超过 MAIX_MAX_ITEMS）
 * @param out 输出缓冲区
 * @param cap 输出容量
 * @return payload 字节数；id 不支持、n 超限或 cap 不够时返回 0
 *
 * 纯函数，可重入。
 */
size_t maix_msg_pack(const maix_msg_t *msg, uint8_t *out, size_t cap);

/**
 * @brief 把收到的 payload 解包成消息。
 * @param id      帧里的 msg_id
 * @param payload payload，len 为 0 时可以为 NULL
 * @param len     payload 字节数
 * @param out     成功时写入；失败时内容不确定
 * @return 见 maix_msg_result_t
 *
 * 纯函数，可重入。
 */
maix_msg_result_t maix_msg_unpack(uint8_t id, const uint8_t *payload, size_t len, maix_msg_t *out);

#endif /* MAIX_MSG_H */
