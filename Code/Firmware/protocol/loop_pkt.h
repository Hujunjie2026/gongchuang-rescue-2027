/**
 * @file loop_pkt.h
 * @brief 串口回环测试包（命令 uart loop 用）：编码，以及逐字节解析、校验、统计丢包。模块前缀 loop_pkt_ / loop_rx_。
 *
 * 纯 C，不依赖 HAL，可在电脑上测试（tests/test_loop_pkt.c）；电脑端脚本 Code/Tools/uart_loop.py 用同一格式。
 *
 * 包格式（小端，与 MaixCAM2 链路协议的风格一致）：
 *   | 字节 | 0    | 1    | 2..3       | 4      | 5..5+len-1 | 之后 2 字节       |
 *   | 内容 | 0x5A | 0xA5 | seq（u16） | len u8 | payload    | crc16（u16，小端）|
 *   crc16 = CRC-16/CCITT-FALSE（protocol/crc16.h），校验范围 seq..payload，不含帧头。
 * 金标准向量：protocol/vectors/loop_pkt.txt（C 与 Python 共用）。
 *
 * 帧头 5A A5 故意与 MaixCAM2 协议的 AA 55 不同，回环测试的数据误进协议解析器时不会被当成有效帧。
 */
#ifndef LOOP_PKT_H
#define LOOP_PKT_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/** 帧头第 1、2 字节 */
#define LOOP_PKT_SOF0 0x5Au
#define LOOP_PKT_SOF1 0xA5u
/** 帧头（5A A5）的字节数 */
#define LOOP_PKT_SOF_LEN 2u
/** seq 字段在包内的偏移（低字节在前） */
#define LOOP_PKT_OFF_SEQ 2u
/** len 字段在包内的偏移 */
#define LOOP_PKT_OFF_LEN 4u
/** 帧头 2 + seq 2 + len 1；也是 payload 在包内的偏移 */
#define LOOP_PKT_HDR_LEN 5u
/** CRC 字节数 */
#define LOOP_PKT_CRC_LEN 2u
/** 每包固定开销 = 帧头 5 + CRC 2 */
#define LOOP_PKT_OVERHEAD (LOOP_PKT_HDR_LEN + LOOP_PKT_CRC_LEN)
/** payload 上限：len 字段虽是 u8，限制到 200 让一包不超过 207 字节，解析缓冲区也小一些；
 *  len 超过上限的包按损坏处理（触发重新同步） */
#define LOOP_PKT_MAX_PAYLOAD 200u
/** 一包的最大字节数 */
#define LOOP_PKT_MAX_LEN (LOOP_PKT_MAX_PAYLOAD + LOOP_PKT_OVERHEAD)

/**
 * @brief 把一包编码成字节流。
 * @param seq     包序号，0..65535，发送方每包加 1，65535 之后回到 0
 * @param payload 负载数据，len 为 0 时可以为 NULL
 * @param len     负载字节数，0..LOOP_PKT_MAX_PAYLOAD
 * @param out     输出缓冲区
 * @param cap     输出缓冲区容量
 * @return 编码后的字节数（= len + 7）；len 超过上限或 cap 不够时返回 0，out 内容不确定
 *
 * 纯函数，可重入。
 */
size_t loop_pkt_encode(uint16_t seq, const uint8_t *payload, size_t len, uint8_t *out, size_t cap);

/** 接收端统计，全部从 loop_rx_init() 起累计 */
typedef struct
{
    uint32_t good_pkts;     /**< CRC 正确的包数 */
    uint32_t good_bytes;    /**< CRC 正确的包的总字节数（含 7 字节开销） */
    uint32_t crc_errors;    /**< 长度合法、但 CRC 不对的包数 */
    uint32_t lost_pkts;     /**< 按 seq 跳号推算丢失的包数（第一包之前的不算） */
    uint32_t skipped_bytes; /**< 为了找帧头而丢弃的字节数（垃圾字节、坏包里的字节） */
} loop_rx_stats_t;

/** 解析器状态；调用方分配（可以是静态变量），只通过下面的函数访问 */
typedef struct
{
    uint8_t buf[LOOP_PKT_MAX_LEN]; /**< 当前正在拼的一包 */
    size_t n;                      /**< buf 里已有的字节数 */
    bool have_seq;                 /**< 是否已经收到过至少一个好包（之后才统计 seq 跳号） */
    uint16_t next_seq;             /**< 期望的下一个 seq */
    loop_rx_stats_t stats;         /**< 统计 */
} loop_rx_t;

/**
 * @brief 收到一个好包时的回调。
 * @param seq     包序号
 * @param payload 负载，指向解析器内部缓冲区，只在回调期间有效
 * @param len     负载字节数，0..LOOP_PKT_MAX_PAYLOAD
 * @param ctx     loop_rx_feed() 传入的上下文
 */
typedef void (*loop_rx_cb_t)(uint16_t seq, const uint8_t *payload, size_t len, void *ctx);

/**
 * @brief 初始化（或清零）解析器和统计。
 * @param rx 解析器
 */
void loop_rx_init(loop_rx_t *rx);

/**
 * @brief 喂入一段收到的字节；每拼出一个 CRC 正确的包就调用一次 cb。
 * @param rx   解析器
 * @param data 字节，n 为 0 时可以为 NULL
 * @param n    字节数；一包可以分多次喂入（半包），一次也可以包含多包（粘包）
 * @param cb   好包回调，可以为 NULL（只统计）
 * @param ctx  原样传给 cb
 *
 * 遇到垃圾字节、len 超过上限或 CRC 错误时丢掉帧头第一个字节，从下一个字节重新找帧头，
 * 所以紧跟在坏数据后面的好包不会被连带丢掉。不可重入（同一个 rx 只能有一个调用者），不能在中断里调用。
 */
void loop_rx_feed(loop_rx_t *rx, const uint8_t *data, size_t n, loop_rx_cb_t cb, void *ctx);

#endif /* LOOP_PKT_H */
