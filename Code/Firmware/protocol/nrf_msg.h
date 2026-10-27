/**
 * @file nrf_msg.h
 * @brief nRF 无线链路（PC ⇄ 车）的应用层消息编号。模块前缀 nrf_msg_ / NRF_MSG_。
 *
 * 纯 C，不依赖 HAL。依据：Docs/protocols/nrf-link.md §3（编号表以该文档为准，两边同步改）。
 */
#ifndef NRF_MSG_H
#define NRF_MSG_H

#include <stdint.h>

/** 消息编号（nrf-link.md §3）。0x10–0x1F 车→PC 遥测；0x20–0x2F PC→车 控制与调参（比赛模式全部丢弃）；
 *  0x30–0x3F 链路维护 */
typedef enum
{
    NRF_MSG_TLM_STATE = 0x10,   /**< 车→PC：模式、比赛已用时间、错误标志、链路计数 */
    NRF_MSG_TLM_POSE = 0x11,    /**< 车→PC：位姿（EKF 完成后才发） */
    NRF_MSG_TLM_POWER = 0x12,   /**< 车→PC：电池电压 */
    NRF_MSG_TLM_SENSORS = 0x13, /**< 车→PC：传感器读数（传感器驱动完成后才发） */
    NRF_MSG_PARAM_VALUE = 0x14, /**< 车→PC：对 PARAM_GET / PARAM_SET 的应答 */
    NRF_MSG_PARAM_GET = 0x20,   /**< PC→车：读一个参数（仅调试模式） */
    NRF_MSG_CMD_DRIVE = 0x21,   /**< PC→车：左右轮目标速度（仅调试模式；本批不接执行器） */
    NRF_MSG_CMD_SERVO = 0x22,   /**< PC→车：夹爪角度（仅调试模式；本批不接执行器） */
    NRF_MSG_CMD_MODE = 0x23,    /**< PC→车：切换测试模式（仅调试模式；本批不实现） */
    NRF_MSG_PARAM_SET = 0x24,   /**< PC→车：写一个参数（仅调试模式） */
    NRF_MSG_PING = 0x30,        /**< PC→车：测往返时间，任何模式都应答 */
    NRF_MSG_PONG = 0x31,        /**< 车→PC：对 PING 的应答，原样带回 PC 的序号和时间戳 */
} nrf_msg_id_t;

/** 控制与调参分区的首、末编号（含），比赛模式整段丢弃（nrf-link.md §3） */
#define NRF_MSG_CTRL_FIRST 0x20u
#define NRF_MSG_CTRL_LAST 0x2Fu

#endif /* NRF_MSG_H */
