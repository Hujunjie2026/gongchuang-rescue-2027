/**
 * @file maix_link.h
 * @brief MaixCAM2 ⇄ STM32 链路的帧层：编码，以及逐字节解析、CRC 与版本检查、按 seq 统计丢帧。模块前缀 maix_。
 *
 * 纯 C，不依赖 HAL，可在电脑上测试（tests/test_maix_link.c）；Python 版本在 Code/Vision/link/maix_link.py。
 * 依据：Docs/protocols/maixcam-stm32.md v0.2 §2（帧格式与 v0.2 约定 1–5）。
 * 金标准向量：protocol/vectors/maix_frames.txt（gen_maix_vectors.py 按协议表独立生成，C 与 Python 共用）。
 *
 * 帧格式（小端）：
 *   | 字节 | 0..1  | 2   | 3      | 4   | 5..6     | 7..7+len-1 | 之后 2 字节             |
 *   | 内容 | AA 55 | ver | msg_id | seq | len(u16) | payload    | crc16（小端，ver..payload）|
 * 本层只管帧：msg_id 是否认识、payload 长度是否符合消息定义，由消息层（maix_msg.h）判断。
 */
#ifndef MAIX_LINK_H
#define MAIX_LINK_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/** 帧头第 1、2 字节（先发 0xAA） */
#define MAIX_SOF0 0xAAu
#define MAIX_SOF1 0x55u
/** 当前协议版本（协议 §2） */
#define MAIX_VER 0x01u
/** SOF 字节数 */
#define MAIX_SOF_LEN 2u
/** ver、msg_id、seq、len 在帧内的偏移 */
#define MAIX_OFF_VER 2u
#define MAIX_OFF_ID  3u
#define MAIX_OFF_SEQ 4u
#define MAIX_OFF_LEN 5u
/** 帧头总长 = SOF 2 + ver 1 + msg_id 1 + seq 1 + len 2；也是 payload 在帧内的偏移 */
#define MAIX_HDR_LEN 7u
/** CRC 字节数 */
#define MAIX_CRC_LEN 2u
/** 每帧固定开销 */
#define MAIX_OVERHEAD (MAIX_HDR_LEN + MAIX_CRC_LEN)
/** 整帧上限 256 字节（协议 v0.2 约定 2，含帧头和 CRC） */
#define MAIX_MAX_FRAME 256u
/** payload 上限 = 256 − 9 = 247 */
#define MAIX_MAX_PAYLOAD (MAIX_MAX_FRAME - MAIX_OVERHEAD)

/**
 * @brief 把一帧编码成字节流。
 * @param msg_id  消息类型（协议 §3）
 * @param seq     发送序号，0..255，发送方每帧加 1
 * @param payload 消息内容，len 为 0 时可以为 NULL
 * @param len     payload 字节数，0..MAIX_MAX_PAYLOAD
 * @param out     输出缓冲区
 * @param cap     输出容量
 * @return 帧字节数（= len + 9）；len 超限或 cap 不够返回 0
 *
 * 纯函数，可重入。
 */
size_t maix_frame_encode(uint8_t msg_id, uint8_t seq, const uint8_t *payload, size_t len,
                         uint8_t *out, size_t cap);

/** 帧层接收统计，从 maix_rx_init() 起累计 */
typedef struct
{
    uint32_t good_frames;   /**< CRC 正确、版本相符、已交给回调的帧数 */
    uint32_t crc_errors;    /**< 长度合法但 CRC 不对的帧数 */
    uint32_t ver_errors;    /**< CRC 正确但 ver ≠ 0x01 的帧数（协议 v0.2 约定 3：丢弃） */
    uint32_t lost_frames;   /**< 按 seq 跳号推算的丢帧数（v0.2 约定 4；第一帧之前的不算） */
    uint32_t skipped_bytes; /**< 为找帧头丢弃的字节数（垃圾、坏帧、len 超限的假帧头） */
} maix_rx_stats_t;

/** 解析器状态；调用方分配。stats 字段可以直接读取（只读）；其余字段只通过下面的函数修改 */
typedef struct
{
    uint8_t buf[MAIX_MAX_FRAME]; /**< 当前正在拼的一帧（滑动窗口） */
    size_t n;                    /**< buf 里已有的字节数 */
    bool have_seq;               /**< 是否收到过至少一个好帧（之后才统计 seq 跳号） */
    uint8_t next_seq;            /**< 期望的下一个 seq */
    maix_rx_stats_t stats;       /**< 统计 */
} maix_rx_t;

/**
 * @brief 收到一个好帧（CRC 正确、版本相符）时的回调。
 * @param msg_id  消息类型（是否认识由回调方判断）
 * @param seq     发送序号
 * @param payload 消息内容，指向解析器内部缓冲区，只在回调期间有效
 * @param len     payload 字节数，0..MAIX_MAX_PAYLOAD
 * @param ctx     maix_rx_feed() 传入的上下文
 */
typedef void (*maix_frame_cb_t)(uint8_t msg_id, uint8_t seq, const uint8_t *payload, size_t len,
                                void *ctx);

/**
 * @brief 初始化（或清零）解析器和统计。
 * @param rx 解析器
 */
void maix_rx_init(maix_rx_t *rx);

/**
 * @brief 喂入一段收到的字节；每拼出一个好帧调用一次 cb。
 * @param rx   解析器
 * @param data 字节，n 为 0 时可以为 NULL
 * @param n    字节数；一帧可以分多次喂入（半帧），一次也可以包含多帧（粘包）
 * @param cb   好帧回调，可以为 NULL（只统计）
 * @param ctx  原样传给 cb
 *
 * 遇到垃圾字节、len > 247 或 CRC 错时只丢窗口开头 1 个字节再重新找 SOF，紧跟在坏数据后面的好帧不受影响。
 * CRC 正确但版本不符的帧整帧丢弃（它确实是一帧，只是版本不对）。
 * 不可重入（同一个 rx 只能有一个调用者），不能在中断里调用。
 */
void maix_rx_feed(maix_rx_t *rx, const uint8_t *data, size_t n, maix_frame_cb_t cb, void *ctx);

#endif /* MAIX_LINK_H */
