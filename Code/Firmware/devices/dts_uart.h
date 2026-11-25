/**
 * @file dts_uart.h
 * @brief DTS6012M UART 开流命令及主目标测距解析，见《DTS6012M 用户手册》§2、§9.1.3.1。
 */
#ifndef DTS_UART_H
#define DTS_UART_H

#include <stdbool.h>
#include <stdint.h>

/** 每路串口独占一个零初始化实例；23 字节为 7 字节头、14 字节数据和 2 字节 CRC。 */
typedef struct
{
    uint32_t frames;   /**< CRC 合格的完整测量帧数，含无目标和越界；按 uint32_t 回绕。 */
    uint32_t errors;   /**< 被拒绝的候选帧头或 CRC 个数；量程外的完整帧不计入。 */
    uint8_t frame[23]; /**< 短应答与测量帧共用的接收缓冲区。 */
    uint8_t used;      /**< 当前保留的字节数。 */
} dts_uart_parser_t;

/** §9.1.3.1 开始测量命令，按数组顺序发送一次即可。 */
extern const uint8_t dts_uart_start_frame[9];

/**
 * @brief 输入一个字节，仅在收齐有效主目标距离时更新输出。
 *        CRC 合格的单字节载荷开流应答直接跳过，保留 frames、errors 和距离输出。
 * @param parser 非空，每路接收任务独占；同一实例不可重入。
 * @param byte 按线路顺序输入的一个字节，0 至 255。
 * @param mm 非空，成功时写入 200 至 20000 mm，失败或未收齐时保留原值。
 * @return 本字节结束一帧有效测距时为 true；false 且 frames 变化表示完整无目标帧。
 */
bool dts_uart_feed(dts_uart_parser_t *parser, uint8_t byte, uint16_t *mm);

#endif
