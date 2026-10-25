"""生成 MaixCAM2 ⇄ STM32 协议的金标准测试向量（maix_frames.txt、maix_msgs.txt）。

独立来源：本脚本**不调用**任何协议实现（C 的 maix_link/maix_msg、Python 的 Code/Vision/link），
而是按 Docs/protocols/maixcam-stm32.md v0.2 的表格逐字段用 ``struct`` 拼字节，CRC 用 CPython
``binascii.crc_hqx(data, 0xFFFF)``（CRC-16/CCITT-FALSE 的独立实现，对 "123456789" 给出 0x29B1）。
两端实现都必须逐字节复现这里的结果。

用法（只在协议改动时重新生成，生成结果入库）::

    python gen_maix_vectors.py
"""

from __future__ import annotations

import binascii
import struct
from pathlib import Path

HERE = Path(__file__).resolve().parent
SOF = b"\xaa\x55"
VER = 0x01

# 每条消息：名字、msg_id、字段值、按协议表逐字段的 struct 格式（小端、无填充）
MSGS = [
    ("HEARTBEAT", 0x01, [123456789, 1, 0, 3], "<IBBB"),
    ("TIME_SYNC_REQ", 0x02, [0xFFFFFFF0], "<I"),
    ("POSE", 0x03, [1000, 1500, -300, -17999], "<Ihhh"),
    ("POSE", 0x03, [0, 32767, -32768, 18000], "<Ihhh"),  # i16 两端极值、theta 上限
    ("STATUS", 0x81, [1, 0, 30, 15, 0], "<BBBBH"),
    ("TIME_SYNC_RESP", 0x82, [0xFFFFFFF0, 42], "<II"),
    ("OPPONENT", 0x84, [5000, 1, 800, -200, 150, -50, 9000, 200], "<IBhhhhhB"),
    ("CLAW_CHECK", 0x86, [7000, 2, 1, 0, 0, 1, 1, 250], "<IBBBBBBh"),
]
# 可变长度消息：头部 + n 个条目
TARGETS = ("TARGETS", 0x83, 6000,
           [(0, 3, 400, 120, 230, 0), (3, 9, 650, -80, 199, 0)], "<BBhhBB")
# 边界：30 个目标 = 5 + 240 = 245 字节 payload；这里也是 n 的上限（v0.2 §3）
TARGETS_FULL = ("TARGETS", 0x83, 0xFFFFFFFF,
                [(i % 5, i, -32768 + i, 32767 - i, 255, 0) for i in range(30)], "<BBhhBB")
LANDMARKS = ("LANDMARKS", 0x85, 6500, [(4, 1200, 0, -9000, 180)], "<BhhhB")
LANDMARKS_EMPTY = ("LANDMARKS", 0x85, 1, [], "<BhhhB")


def crc16(data: bytes) -> int:
    """CRC-16/CCITT-FALSE（binascii 的独立实现）。"""
    return binascii.crc_hqx(data, 0xFFFF)


def frame(msg_id: int, seq: int, payload: bytes) -> bytes:
    """按协议 §2 拼一帧：SOF | ver | msg_id | seq | len(u16) | payload | crc16(小端，范围 ver..payload)。"""
    body = struct.pack("<BBBH", VER, msg_id, seq, len(payload)) + payload
    return SOF + body + struct.pack("<H", crc16(body))


def main() -> None:
    """生成两个向量文件。"""
    msg_lines = []
    frame_lines = []
    # 定长消息
    for name, mid, vals, fmt in MSGS:
        payload = struct.pack(fmt, *vals)
        msg_lines.append(f"{name} {' '.join(str(v) for v in vals)} {payload.hex().upper()}")
    # 变长消息：字段 = cam_us n 然后逐条目展开
    for name, mid, cam_us, items, fmt in (TARGETS, TARGETS_FULL, LANDMARKS, LANDMARKS_EMPTY):
        payload = struct.pack("<IB", cam_us, len(items)) + b"".join(struct.pack(fmt, *it) for it in items)
        flat = [cam_us, len(items)] + [v for it in items for v in it]
        msg_lines.append(f"{name} {' '.join(str(v) for v in flat)} {payload.hex().upper()}")
    # 帧：几种 msg_id / seq（含 255）/ 空 payload
    for mid, seq, payload in [(0x01, 0, struct.pack("<IBBB", 123456789, 1, 0, 3)),
                              (0x82, 255, struct.pack("<II", 0xFFFFFFF0, 42)),
                              (0x04, 7, b""),
                              (0x83, 128, struct.pack("<IB", 6000, 0)),
                              (0x83, 1, bytes(range(247)))]:  # payload 247 = 上限，整帧正好 256 字节
        frame_lines.append(f"{mid:02X} {seq} {payload.hex().upper() or '-'} {frame(mid, seq, payload).hex().upper()}")

    head = ("# 生成：Code/Firmware/protocol/vectors/gen_maix_vectors.py（按协议 v0.2 逐字段 struct 拼接 + "
            "binascii CRC，不依赖任何协议实现）\n")
    (HERE / "maix_msgs.txt").write_text(
        "# MaixCAM2 ⇄ STM32 各消息 payload 的金标准向量（C tests/test_maix_msg.c 与 Python Code/Vision/link/tests 共用）\n"
        + head
        + "# 格式：每行「消息名  字段值（按协议表顺序；TARGETS/LANDMARKS 为 cam_us n 再逐条目展开）  payload 十六进制」\n"
        + "\n".join(msg_lines) + "\n", encoding="utf-8", newline="\n")
    (HERE / "maix_frames.txt").write_text(
        "# MaixCAM2 ⇄ STM32 帧编码金标准向量（C tests/test_maix_link.c 与 Python Code/Vision/link/tests 共用）\n"
        + head
        + "# 帧格式（协议 §2）：AA 55 | ver 01 | msg_id | seq | len u16 小端 | payload | crc16 小端（范围 ver..payload）\n"
        + "# 格式：每行「msg_id（2 位十六进制）  seq（十进制）  payload 十六进制（空写 -）  帧十六进制」\n"
        + "\n".join(frame_lines) + "\n", encoding="utf-8", newline="\n")


if __name__ == "__main__":
    main()
