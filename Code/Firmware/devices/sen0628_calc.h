/**
 * @file sen0628_calc.h
 * @brief SEN0628 点阵激光（VL53L7CX + RP2040 中转）I²C 包协议的纯逻辑：组命令包、解析应答头、取距离。模块前缀 sen0628_。
 *
 * 协议（DFRobot_MatrixLidar commit 058db6ca，DFRobot_MatrixLidar.cpp）：
 *   命令：0x55 | 参数个数+1 高字节 | 参数个数+1 低字节 | 命令码 | 参数...（sCmdSendPkt_t）
 *   应答：状态 | 命令码 | 长度低 | 长度高 | 数据...（sCmdRecvPkt_t）
 *         状态 0x53 成功、0x63 失败（数据第 1 字节是错误码）、0xFF 还没准备好（库每 17 ms 再读一次状态）。
 *   主机按「先读 1 字节状态 → 不是 0xFF 再读 1 字节命令码 → 读 2 字节长度 → 按 32 字节分块读数据」的顺序读。
 *   ALLData（命令 2）的数据是 N×N 个 uint16 小端距离（mm），行优先（例程 get8_8Data：buf[i*8+j]，i 为 Y 行）。
 *   设置测距模式（命令 1）参数 4 字节 {0,0,0,N}，N = 4 或 8；库在成功后等 5 s 才继续。
 * 不依赖 HAL，电脑端有单元测试（tests/test_sen0628_calc.c）。
 */
#ifndef SEN0628_CALC_H
#define SEN0628_CALC_H

#include <stddef.h>
#include <stdint.h>

/** 默认 I²C 地址（库构造函数默认 0x33；板上拨码 0x30–0x33） */
#define SEN0628_I2C_ADDR 0x33u

#define SEN0628_HEAD 0x55u           /**< 命令包头 */
#define SEN0628_STATUS_OK 0x53u      /**< 应答成功 */
#define SEN0628_STATUS_FAIL 0x63u    /**< 应答失败 */
#define SEN0628_STATUS_BUSY 0xFFu    /**< 还没准备好，过一会儿再读状态 */

#define SEN0628_CMD_SETMODE 1u       /**< 设置测距模式 4×4 / 8×8 */
#define SEN0628_CMD_ALLDATA 2u       /**< 读全部测点 */

/** 一次读的分块长度（库 I2C_ACHE_MAX_LEN） */
#define SEN0628_CHUNK 32u
/** 8×8 模式测点数 */
#define SEN0628_ZONES_8X8 64u
/** 应答数据长度上限：8×8 × 2 字节；超过就当包错（库的上限是 1000，那是 malloc 的保护） */
#define SEN0628_DATA_MAX (SEN0628_ZONES_8X8 * 2u)
/** 命令包最大长度：4 字节头 + 设置模式的 4 字节参数 */
#define SEN0628_CMD_MAX 8u

/** 应答头（状态之后 3 字节）的解析结果 */
typedef enum
{
    SEN0628_RESP_OK = 0,   /**< 成功，len 有效 */
    SEN0628_RESP_FAIL,     /**< 设备回「失败」，len 有效（数据第 1 字节是错误码） */
    SEN0628_RESP_BAD       /**< 状态字节非法、命令码不符或长度超限 */
} sen0628_resp_t;

/**
 * @brief 组命令包。
 * @param cmd   命令码
 * @param args  参数，可以为 NULL（nargs = 0）
 * @param nargs 参数个数，0..4
 * @param out   输出缓冲，至少 SEN0628_CMD_MAX 字节
 * @return 包长度（4 + nargs）；nargs 超限返回 0
 */
size_t sen0628_build_cmd(uint8_t cmd, const uint8_t *args, size_t nargs, uint8_t *out);

/**
 * @brief 组「设置测距模式」命令包。
 * @param side 每边测点数，4 或 8
 * @param out  输出缓冲，至少 SEN0628_CMD_MAX 字节
 * @return 包长度 8；side 不是 4 / 8 返回 0
 */
size_t sen0628_build_set_mode(uint8_t side, uint8_t *out);

/**
 * @brief 解析应答头。
 * @param status    第 1 次读到的状态字节（调用方已排除 SEN0628_STATUS_BUSY）
 * @param tail      之后读到的 3 字节：命令码、长度低、长度高
 * @param expect    期望的命令码
 * @param len       输出：数据长度（字节），仅在返回 OK / FAIL 时有效
 * @return 见 sen0628_resp_t
 */
sen0628_resp_t sen0628_parse_head(uint8_t status, const uint8_t tail[3], uint8_t expect,
                                  uint16_t *len);

/**
 * @brief 把 ALLData 数据转成距离数组。
 * @param data  数据，2 × n 字节，uint16 小端
 * @param n     测点数
 * @param mm    输出距离（mm），n 个，行优先
 */
void sen0628_unpack(const uint8_t *data, size_t n, uint16_t *mm);

#endif /* SEN0628_CALC_H */
