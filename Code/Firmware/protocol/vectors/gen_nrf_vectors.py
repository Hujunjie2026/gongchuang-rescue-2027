"""生成 nRF 链路消息的金标准向量 nrf_msgs.txt（C tests/test_nrf_msg.c 与 Python Code/Tools/tests/test_nrf_msg.py 共用）。

按 Docs/protocols/nrf-link.md v0.3 §3–§4 的字段表，用 struct 逐字段拼接（小端），CRC 用 binascii.crc_hqx
（即 CRC-16/CCITT-FALSE，初值 0xFFFF），不依赖任何协议实现，所以能独立检验 C 和 Python 两边。

用法（只在协议改动时重新生成，生成结果入库）：python gen_nrf_vectors.py
"""

from __future__ import annotations

import binascii
import struct
from pathlib import Path

# 输出目录：与本脚本同目录
HERE = Path(__file__).resolve().parent

# 每条：(消息名, struct 格式, 字段值, 结尾补零字节数)
MSGS: list[tuple[str, str, tuple[int, ...], int]] = [
    # t_ms mode match_ms flags rx_frames rx_denied tx_fail vbat_mv v5_mv cmd_exec
    ("TLM_STATE", "<IBIBHHHHHH", (123456, 1, 65000, 0x03, 1000, 7, 2, 11870, 0, 42), 0),
    ("TLM_STATE", "<IBIBHHHHHH", (0xFFFFFFFF, 0, 0, 0, 0xFFFF, 0, 0xFFFF, 0, 0, 0xFFFF), 0),
    ("CMD_ACK", "<HBB", (513, 0x21, 3), 0),
    ("PONG", "<HII", (513, 0xDEADBEEF, 42), 0),
    ("PARAM_VALUE", "<HHBi", (9, 2, 0, 76), 0),
    ("PARAM_VALUE", "<HHBi", (0xFFFF, 0xFFFF, 1, -2147483648), 0),
    ("TEST_BURST", "<II", (7, 1000000), 14),
    ("PING", "<HI", (65535, 123), 0),
    ("PARAM_GET", "<HH", (100, 1), 0),
    ("PARAM_SET", "<HHi", (101, 1, -50), 0),
    ("CMD_DRIVE", "<Hhh", (65535, 300, -300), 0),
    ("CMD_WHEELS", "<HhhH", (0x1234, -300, 230, 65535), 0),  # 独立有符号占空比与最长时限
    ("CMD_KEEP", "<HH", (0xABCD, 0x1234), 0),  # 续保命令序号独立于运动序号
    ("CMD_SERVO", "<Hh", (0, -4500), 0),
    ("CMD_MODE", "<HB", (7, 2), 0),
    ("DIAG_SUB", "<HBB", (65535, 2, 4), 0),
    ("TLM_WDG", "<I6H", (678, 0, 20, 2, 255, 65534, 65535), 0),
    ("TLM_ROUTE", "<III5B", (305419896, 4275878552, 4275878552, 4, 2, 3, 17, 4), 0),
    ("TLM_DTS", "<I3H", (305419896, 0, 512, 65535), 0),
    ("TLM_HWT101", "<Ihi", (305419896, -1234, -120000), 0),
    ("TLM_HEALTH", "<IBIIHH", (12345, 3, 4000000000, 9, 65534, 65535), 0),
    ("TLM_ENCODER", "<Iii", (0xFFFFFFFE, -2147483648, 2147483647), 0),
    ("TLM_TOF_ROW", "<IB8H", (246, 7, 0, 1, 16, 256, 1000, 2000, 4000, 65535), 0),
    ("TLM_IMU", "<I3h3i", (0xFEDCBA98, -8000, 0, 8000, -1000000, 76543, 1000000), 0),
]

# 无线包示例：CMD_ACK(seq=513, msg_id=0x21, status=3) 用帧层（同 MaixCAM2 链路：AA 55 ver id seq len16 payload crc16）
# 包成一帧，帧序号 = 5，再放进 32 字节静态包：第 0 字节 = 帧长，其余补 0（nrf-link.md §2 实测）
PKT_ID = 0x15
PKT_SEQ = 5
PKT_FIELDS = (513, 0x21, 3)
PKT_PAYLOAD = struct.pack("<HBB", *PKT_FIELDS)
FRAME_VER = 0x01
PKT_LEN = 32


def radio_packet() -> bytes:
    """按 nrf-link.md §2 拼出一个完整的 32 字节无线包。

    Returns:
        32 字节。
    """
    body = struct.pack("<BBBH", FRAME_VER, PKT_ID, PKT_SEQ, len(PKT_PAYLOAD)) + PKT_PAYLOAD
    frame = b"\xAA\x55" + body + struct.pack("<H", binascii.crc_hqx(body, 0xFFFF))
    pkt = bytes([len(frame)]) + frame
    return pkt + bytes(PKT_LEN - len(pkt))


def main() -> None:
    """生成 nrf_msgs.txt（UTF-8、LF，与本脚本同目录）。"""
    lines = [
        "# nRF 链路各消息 payload 的金标准向量（C tests/test_nrf_msg.c 与 Python Code/Tools/tests/test_nrf_msg.py 共用）",
        "# 生成：Code/Firmware/protocol/vectors/gen_nrf_vectors.py（按 nrf-link.md §3–§4 逐字段 struct 拼接，不依赖任何协议实现）",
        "# 格式：每行「消息名  字段值（按协议表顺序）  payload 十六进制」；RADIO_PKT 行为「msg_id seq 字段值  32 字节无线包」",
    ]
    for name, fmt, vals, pad in MSGS:
        payload = struct.pack(fmt, *vals) + bytes(pad)
        lines.append(" ".join([name, *map(str, vals), payload.hex().upper()]))
    lines.append(" ".join(["RADIO_PKT", str(PKT_ID), str(PKT_SEQ), *map(str, PKT_FIELDS), radio_packet().hex().upper()]))
    (HERE / "nrf_msgs.txt").write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")


if __name__ == "__main__":
    main()
