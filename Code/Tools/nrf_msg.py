"""nRF 链路（PC ⇄ 车）的消息层：各消息 payload 的打包与解包（与固件 Code/Firmware/protocol/nrf_msg.c 同一规格）。

现行协议见 Docs/protocols/nrf-link.md §3。历史字段仅供离线解码与测试向量使用；本模块只转换字节。两端共用金标准向量
Code/Firmware/protocol/vectors/nrf_msgs.txt（gen_nrf_vectors.py 按字段表独立生成）。
帧层与 MaixCAM2 链路相同，用 Code/Vision/link/maix_link.py（AA 55 ver id seq len crc16）。
"""

from __future__ import annotations

import struct

# 消息编号（nrf-link.md §3）
TLM_STATE = 0x10
PARAM_VALUE = 0x14
CMD_ACK = 0x15
TLM_IMU = 0x16
TLM_TOF_ROW = 0x17
TLM_ENCODER = 0x18
TLM_HEALTH = 0x19
TLM_WDG = 0x1A
TLM_HWT101 = 0x1B
RUN_RESPONSE = 0x1C
TLM_DTS = 0x1D
TLM_ROUTE = 0x1E
PRESET_START, PRESET_STOP = 8, 9
PARAM_GET = 0x20
CMD_DRIVE = 0x21
CMD_SERVO = 0x22
CMD_MODE = 0x23
PARAM_SET = 0x24
DIAG_SUB = 0x25
CMD_WHEELS = 0x26
CMD_KEEP = 0x27
RUN_REQUEST = 0x28
PING = 0x30
PONG = 0x31
TEST_BURST = 0x32

# 每个编号的 (名字, struct 格式, 结尾补零字节数)；字段顺序同 nrf-link.md §3
FORMATS: dict[int, tuple[str, str, int]] = {
    RUN_REQUEST: ("RUN_REQUEST", "<BBII12B", 0),   # op、tag、轮号、arg、12 字节正文
    RUN_RESPONSE: ("RUN_RESPONSE", "<BBIB15B", 0), # op、tag、轮号、状态、15 字节正文
    # t_ms mode match_ms flags rx_frames rx_denied tx_fail vbat_mv v5_mv cmd_exec（v0.3 并入原 TLM_POWER）
    TLM_STATE: ("TLM_STATE", "<IBIBHHHHHH", 0),
    PARAM_VALUE: ("PARAM_VALUE", "<HHBi", 0),  # seq id status value
    CMD_ACK: ("CMD_ACK", "<HBB", 0),           # seq msg_id status
    TLM_IMU: ("TLM_IMU", "<I3h3i", 0),       # 采样时刻 µs、三轴 mg、三轴 mdps
    TLM_TOF_ROW: ("TLM_TOF_ROW", "<IB8H", 0), # 传感器原始帧号、行号、八个 mm
    TLM_ENCODER: ("TLM_ENCODER", "<Iii", 0),  # 采样时刻 µs、电机 A 和 B 的累计 counts
    TLM_HEALTH: ("TLM_HEALTH", "<IBIIHH", 0), # ms、在线位、两路错误数与数据年龄
    TLM_WDG: ("TLM_WDG", "<I6H", 0),         # ms、六项报到年龄 ms（0xffff=未监视）
    TLM_ROUTE: ("TLM_ROUTE", "<III5B", 0),   # ms、本轮/待归档轮号、阶段、路线原因、标志、归档原因位、TF 状态
    TLM_DTS: ("TLM_DTS", "<I3H", 0),         # 快照 ms，右、左、后 mm，0xffff 表示无有效距离
    TLM_HWT101: ("TLM_HWT101", "<Ihi", 0),   # 主控接收时刻 ms、航向 cdeg、Z 轴角速度 mdps
    DIAG_SUB: ("DIAG_SUB", "<HBB", 0),         # 命令序号、流掩码、档位
    PARAM_GET: ("PARAM_GET", "<HH", 0),        # seq id
    CMD_DRIVE: ("CMD_DRIVE", "<Hhh", 0),       # seq left_mm_s right_mm_s
    CMD_WHEELS: ("CMD_WHEELS", "<HhhH", 0),   # seq、左右履带占空比 ‰、持续 ms
    CMD_KEEP: ("CMD_KEEP", "<HH", 0),           # seq、当前运动命令序号
    CMD_SERVO: ("CMD_SERVO", "<Hh", 0),        # seq angle_cdeg
    CMD_MODE: ("CMD_MODE", "<HB", 0),          # seq test_mode
    PARAM_SET: ("PARAM_SET", "<HHi", 0),       # seq id value
    PING: ("PING", "<HI", 0),                  # seq pc_us
    PONG: ("PONG", "<HII", 0),                 # seq pc_us mcu_us
    TEST_BURST: ("TEST_BURST", "<II", 14),     # idx mcu_us，再补 14 个 0 凑满 22 字节
}
# 名字 → 编号
IDS: dict[str, int] = {name: mid for mid, (name, _, _) in FORMATS.items()}

# PARAM_VALUE.status（nrf-link.md §4）
PARAM_STATUS = {0: "ok", 1: "unknown", 2: "read-only", 3: "not-implemented", 4: "out-of-range"}
# CMD_ACK.status
ACK_STATUS = {0: "ok", 3: "not-implemented", 4: "out-of-range"}
# 带命令序号、要等应答的 PC→车 命令，以及各自的应答编号（nrf-link.md §5）
REPLY_OF = {PARAM_GET: PARAM_VALUE, PARAM_SET: PARAM_VALUE, CMD_DRIVE: CMD_ACK, CMD_SERVO: CMD_ACK,
            CMD_MODE: CMD_ACK, DIAG_SUB: CMD_ACK, CMD_WHEELS: CMD_ACK, CMD_KEEP: CMD_ACK}
# TLM_STATE.flags 各位
FLAG_SELFTEST_FAIL = 0x01
FLAG_VISION_ONLINE = 0x02
# 无线包有效数据上限（第 0 字节是长度），以及帧层开销 9 字节 → 车发出的 payload 最多 22 字节
PKT_DATA_MAX = 31


def pack(msg_id: int, *fields: int) -> bytes:
    """按字段表打包一条消息的 payload。

    Args:
        msg_id: 消息编号。
        *fields: 字段值，顺序同 nrf-link.md §3。

    Returns:
        payload 字节。

    Raises:
        KeyError: 编号未定义。
        struct.error: 字段个数或取值范围不对。
    """
    _, fmt, pad = FORMATS[msg_id]
    return struct.pack(fmt, *fields) + bytes(pad)


def unpack(msg_id: int, payload: bytes) -> tuple[int, ...]:
    """按字段表解包 payload；长度必须正好符合定义（与固件 nrf_msg_unpack 一致）。

    Args:
        msg_id: 消息编号。
        payload: 内容。

    Returns:
        字段值元组（TEST_BURST 不含补零部分）。

    Raises:
        KeyError: 编号未定义。
        ValueError: 长度不符。
    """
    _, fmt, pad = FORMATS[msg_id]
    n = struct.calcsize(fmt)
    if len(payload) != n + pad:
        raise ValueError(f"msg 0x{msg_id:02X}: payload {len(payload)} bytes, expected {n + pad}")
    return struct.unpack(fmt, payload[:n])
