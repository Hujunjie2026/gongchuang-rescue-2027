/**
 * @file uart_loop.h
 * @brief 串口收发压力测试（命令 uart loop）：一边发带 CRC 的随机数据包，一边收对方的包并校验、统计丢包。
 *
 * 用法与判定见 Docs/tests/measurement-guide.md T12（A 链路层）；包格式见 protocol/loop_pkt.h。
 *   - USART2：电脑端 Code/Tools/uart_loop.py 经 MIXHUB 串口 A 同时收发，两个方向各自统计。
 *   - USART3：PD8（TX）与 PD9（RX）用杜邦线短接做自环，本机发、本机收。
 * 只供台架调试；比赛模式下必须拒绝（见 cli_task.c 命令分发处的 TODO）。
 *
 * TODO(胡珺杰): 测试期间命令行任务临时充当 USART2/USART3 流缓冲区的唯一读者（uart_rx 要求单读者）。
 *   以后 vision_link（USART2）、sensors（USART3，HWT101）任务常驻读这两个口时，本测试必须改成
 *   先让那些任务暂停读取，或者干脆在那些任务里实现，否则两个读者会互相抢数据。
 */
#ifndef UART_LOOP_H
#define UART_LOOP_H

#include <stdbool.h>
#include <stdint.h>

#include "loop_pkt.h"
#include "uart_rx.h"

/** 一次测试的结果 */
typedef struct
{
    uint32_t tx_pkts;           /**< 成功发出的包数 */
    uint32_t tx_fail;           /**< 发送失败（超时或出错）的包数 */
    uint32_t tx_bytes;          /**< 成功发出的字节数（含 7 字节包开销） */
    loop_rx_stats_t rx;         /**< 接收解析统计：好包、CRC 错、按 seq 推算的丢包、丢弃字节 */
    uart_rx_stats_t uart_delta; /**< 测试期间串口驱动层统计的增量（DMA 收到的总字节、流缓冲区溢出、ORE/FE/NE） */
    uint32_t elapsed_ms;        /**< 从开始发送到接收空闲结束的时间（ms） */
    bool aborted;               /**< 测试途中进入了比赛模式，已停止发送、不再读串口 */
} uart_loop_report_t;

/**
 * @brief 运行一次收发测试，阻塞到发送完成且接收空闲 1 s 为止；途中进入比赛模式则立即停止（rep->aborted）。
 * @param port        串口，UART_PORT_2 或 UART_PORT_3（其他口返回 false）
 * @param payload_len 每包负载字节数，1..LOOP_PKT_MAX_PAYLOAD
 * @param rounds      发送的包数，1..UART_LOOP_MAX_ROUNDS
 * @param rep         输出结果
 * @return 参数合法且接收已启动返回 true（不代表零丢包，看 rep）
 *
 * 开始发送前会打印一行 "uart loop start"，电脑端脚本以它为同步点再开始发。
 * 只能在命令行任务里调用（使用该口的唯一读者身份），不能在中断里调用；
 * USART2 跑 100 万字节约需 12 s，期间命令行不响应其他命令。
 */
bool uart_loop_run(uart_port_t port, uint32_t payload_len, uint32_t rounds,
                   uart_loop_report_t *rep);

/** rounds 上限：200 字节负载时约 2070 万字节，足够；seq 会多次回绕，解析器能正确处理 */
#define UART_LOOP_MAX_ROUNDS 100000u

#endif /* UART_LOOP_H */
