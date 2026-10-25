"""生成 MaixCAM2 ⇄ STM32 协议的金标准测试向量（maix_frames.txt、maix_msgs.txt、maix_parse.txt）。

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
# 帧头长度：SOF 2 + ver 1 + msg_id 1 + seq 1 + len 2（协议 §2）
HDR_LEN = 7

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


def parse_scenarios() -> list[tuple[str, list[bytes], list[tuple[int, int, bytes]], tuple[int, ...]]]:
    """帧解析器的场景：输入字节怎样分段喂入、应交出哪些帧、最后的统计值。

    期望值全部按协议 v0.2 规则手算（注释里写了算法），不运行任何解析器实现。
    skipped_bytes 的计法是解析器接口的一部分（maix_link.h / maix_link.py 文档）：重新找 SOF 时每丢 1 个字节
    计 1；CRC 错或 len 超限的帧只丢开头 1 个字节再往后找，所以它自己剩下的字节（不含 AA 55 时）也逐个计入；
    版本不符的帧整帧移出，不计 skipped。

    Returns:
        每个场景 (名字, 分段输入, 期望帧 [(msg_id, seq, payload)], (good, crc, ver, lost, skipped))。
    """
    sc = []
    status = frame(0x81, 9, b"STATUS")
    sc.append(("single_good", [status], [(0x81, 9, b"STATUS")], (1, 0, 0, 0, 0)))

    # 半帧：按 3、5、剩余三段喂入，第 2 段结束时帧头还没收齐；结果与整帧一次喂入相同
    tg = frame(0x83, 1, b"targets")
    sc.append(("half_frame_split", [tg[:3], tg[3:8], tg[8:]], [(0x83, 1, b"targets")], (1, 0, 0, 0, 0)))
    # 半帧：SOF 两个字节被拆在两段之间
    sc.append(("half_frame_split_sof", [tg[:1], tg[1:]], [(0x83, 1, b"targets")], (1, 0, 0, 0, 0)))
    # 半帧：只到了前 10 个字节（帧头已齐、payload 未齐）就没有下文 → 不交出、不计任何错误（还在等后面的字节）。
    # 与 half_frame_split 合起来覆盖「收齐之前不回调、收齐之后正好回调一次」
    sc.append(("half_frame_incomplete", [tg[:10]], [], (0, 0, 0, 0, 0)))

    # 粘包：两帧一次喂入，第二帧 payload 为空（msg_id 0x04 帧层不关心是否认识）
    ab, empty = frame(0x81, 1, b"ab"), frame(0x04, 2, b"")
    sc.append(("sticky_two", [ab + empty], [(0x81, 1, b"ab"), (0x04, 2, b"")], (2, 0, 0, 0, 0)))
    # 粘包 + 半帧：第一帧末尾和第二帧开头 4 字节在一段里，第二帧其余在下一段
    cut = len(ab) + 4
    sc.append(("sticky_split", [(ab + empty)[:cut], (ab + empty)[cut:]],
               [(0x81, 1, b"ab"), (0x04, 2, b"")], (2, 0, 0, 0, 0)))

    # 垃圾字节：3 个随意字节 + 孤立的 AA（后面跟的是另一个 AA，不是 55）→ 丢 4 个字节后找到帧
    sc.append(("garbage_resync", [b"\x01\x55\x37\xaa" + frame(0x82, 3, b"resp")],
               [(0x82, 3, b"resp")], (1, 0, 0, 0, 4)))

    # CRC 错：第一帧 payload 第 2 个字节翻一位。整帧 12 字节（7 头 + 3 payload + 2 CRC）里除开头的 AA 外
    # 再没有 AA，所以丢掉开头 1 字节后其余字节也逐个丢弃，共计 skipped 12；后面的好帧照常交出
    bad = bytearray(frame(0x81, 1, b"abc"))
    bad[HDR_LEN + 1] ^= 0x10
    assert 0xAA not in bad[1:], "期望值的手算前提：被跳过的字节里没有别的 AA"
    sc.append(("crc_error_recovers", [bytes(bad) + frame(0x81, 2, b"def")],
               [(0x81, 2, b"def")], (1, 1, 0, 0, 12)))

    # CRC 错的外层帧里嵌着一个完整好帧：外层 payload = "xy" + 内层帧 + "z"，外层 CRC 改坏。
    # 外层 CRC 错后只丢 1 字节再找，能找到内层帧；skipped = 外层 7 字节头 + "xy" 2 + "z" 1 + 外层 CRC 2 = 12
    inner = frame(0x84, 6, b"in")
    outer = bytearray(frame(0x81, 5, b"xy" + inner + b"z"))
    outer[-1] ^= 0x01
    skipped_part = bytes(outer[:HDR_LEN + 2]) + bytes(outer[-3:])
    assert 0xAA not in skipped_part[1:], "期望值的手算前提：被跳过的字节里没有别的 AA"
    sc.append(("crc_error_inner_frame", [bytes(outer)], [(0x84, 6, b"in")], (1, 1, 0, 0, 12)))

    # len = 248 的假帧头（超过 247，v0.2 约定 2）：不等 257 字节，立即丢 1 字节重找；假帧头 7 字节全部计 skipped
    fake = bytes([0xAA, 0x55, 0x01, 0x83, 0x00, 248, 0x00])
    sc.append(("oversize_len_resyncs", [fake + frame(0x84, 5, b"opp")],
               [(0x84, 5, b"opp")], (1, 0, 0, 0, 7)))

    # payload 正好 247 字节（上限，整帧 256）：照常交出
    big = bytes(range(247))
    sc.append(("max_payload", [frame(0x83, 1, big)], [(0x83, 1, big)], (1, 0, 0, 0, 0)))

    # 版本不符（v0.2 约定 3）：ver = 0x02 且 CRC 正确 → 整帧丢弃、ver = 1，不计 CRC 错也不计 skipped。
    # 前后各一个好帧（seq 0、1），中间的 v2 帧 seq = 5：v2 帧不得参与丢帧统计，lost 为 0
    # （若错误地按 seq 5 统计，会算出 0→5 丢 4，之后 seq 1 又成了旧帧，lost = 4）
    body = struct.pack("<BBBH", 0x02, 0x81, 5, 1) + b"z"
    v2 = SOF + body + struct.pack("<H", crc16(body))
    sc.append(("version_mismatch", [frame(0x81, 0, b"ok") + v2 + frame(0x81, 1, b"ok")],
               [(0x81, 0, b"ok"), (0x81, 1, b"ok")], (2, 0, 1, 0, 0)))

    # seq（v0.2 约定 4，按 8 位无符号差，差 ≥ 128 为旧帧）：
    #   10、11、14 → 缺 12、13，丢 2；254、255、1 → 只缺 0，丢 1；
    #   50、51、40 → 40 是旧帧，丢 0；50、51、40、52 → 旧帧不能把期望序号拉回 41，52 紧跟 51，丢 0
    for name, seqs, lost in (("seq_gap", [10, 11, 14], 2), ("seq_wraparound", [254, 255, 1], 1),
                             ("seq_old_frame", [50, 51, 40], 0), ("seq_old_no_reset", [50, 51, 40, 52], 0)):
        sc.append((name, [frame(0x81, s, b"s") for s in seqs], [(0x81, s, b"s") for s in seqs],
                   (len(seqs), 0, 0, lost, 0)))
    return sc


def main() -> None:
    """生成三个向量文件。"""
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

    parse_lines = []
    for name, chunks, frames, stats in parse_scenarios():
        frames_txt = ",".join(f"{mid:02X}:{seq}:{p.hex().upper() or '-'}" for mid, seq, p in frames) or "-"
        chunks_txt = "|".join(c.hex().upper() for c in chunks)
        parse_lines.append(f"{name} {chunks_txt} {frames_txt} {' '.join(str(v) for v in stats)}")
    (HERE / "maix_parse.txt").write_text(
        "# MaixCAM2 ⇄ STM32 帧解析器场景向量（C tests/test_maix_link.c 与 Python Code/Vision/link/tests 共用）\n"
        + head
        + "# 每个场景用一个新解析器，按顺序把各段分别喂入（模拟半帧、粘包），最后核对交出的帧和统计值。\n"
        + "# 格式：每行「场景名  输入（各段十六进制，以 | 分隔）  期望交出的帧（msg_id:seq:payload，以 , 分隔；"
        + "payload 空写 -；一帧都不交出写 -）  good_frames crc_errors ver_errors lost_frames skipped_bytes」\n"
        + "\n".join(parse_lines) + "\n", encoding="utf-8", newline="\n")


if __name__ == "__main__":
    main()
