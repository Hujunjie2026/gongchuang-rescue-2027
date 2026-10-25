"""Code/Vision/link 的电脑端测试（pytest），场景与固件 tests/test_maix_link.c、test_maix_msg.c、test_time_sync.c 一一对应。

期望值的独立来源：Code/Firmware/protocol/vectors/maix_frames.txt、maix_msgs.txt（gen_maix_vectors.py 按协议表
逐字段生成，C 与 Python 共用），以及按协议 v0.2 公式手算的数。
运行（在仓库根目录，用 Code/Tools/.venv）：``Code/Tools/.venv/Scripts/python -m pytest Code/Vision/link/tests``
"""

from __future__ import annotations

import struct
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import maix_msg as mm  # noqa: E402
from maix_link import FrameRx, crc16_ccitt, encode_frame  # noqa: E402
from time_sync import TimeSync, cam_to_mcu  # noqa: E402

VECTORS = Path(__file__).resolve().parents[3] / "Firmware" / "protocol" / "vectors"
NAME_TO_ID = {"HEARTBEAT": mm.HEARTBEAT, "TIME_SYNC_REQ": mm.TIME_SYNC_REQ, "POSE": mm.POSE,
              "STATUS": mm.STATUS, "TIME_SYNC_RESP": mm.TIME_SYNC_RESP, "TARGETS": mm.TARGETS,
              "OPPONENT": mm.OPPONENT, "LANDMARKS": mm.LANDMARKS, "CLAW_CHECK": mm.CLAW_CHECK}


def rows(name: str) -> list[list[str]]:
    """读向量文件，去掉注释和空行，每行按空白拆成字段。

    Args:
        name: protocol/vectors 下的文件名。

    Returns:
        每个有效行的字段列表。
    """
    return [ln.split() for ln in (VECTORS / name).read_text(encoding="utf-8").splitlines()
            if ln and not ln.startswith("#")]


def unhex(s: str) -> bytes:
    """十六进制字段转字节（"-" 表示空）。

    Args:
        s: 十六进制字符串。

    Returns:
        字节串。
    """
    return b"" if s == "-" else bytes.fromhex(s)


# ---- seam A：帧编码 ----

def test_crc_check_value() -> None:
    """CRC-16/CCITT-FALSE 标准校验值。"""
    assert crc16_ccitt(b"123456789") == 0x29B1


def test_encode_golden_vectors() -> None:
    """与 C 端共用的帧向量逐字节一致。"""
    rs = rows("maix_frames.txt")
    assert len(rs) >= 4
    for mid, seq, payload_hex, frame_hex in rs:
        assert encode_frame(int(mid, 16), int(seq), unhex(payload_hex)) == unhex(frame_hex)


# ---- seam B：帧解析器 ----

def collect(rx: FrameRx, *chunks: bytes) -> list[tuple[int, int, bytes]]:
    """依次喂入若干段字节。

    Args:
        rx: 解析器。
        *chunks: 字节段。

    Returns:
        收到的 (msg_id, seq, payload) 列表。
    """
    got: list[tuple[int, int, bytes]] = []
    for c in chunks:
        rx.feed(c, lambda i, s, p: got.append((i, s, p)))
    return got


def test_parse_good_split_and_sticky() -> None:
    """好帧整体、拆三段、两帧粘包（含空 payload）。"""
    f = encode_frame(0x81, 9, b"STATUS")
    assert collect(FrameRx(), f) == [(0x81, 9, b"STATUS")]
    assert collect(FrameRx(), f[:3], f[3:8], f[8:]) == [(0x81, 9, b"STATUS")]
    two = encode_frame(0x81, 1, b"ab") + encode_frame(0x04, 2, b"")
    assert collect(FrameRx(), two) == [(0x81, 1, b"ab"), (0x04, 2, b"")]


def test_parse_resync_crc_and_oversize() -> None:
    """开头垃圾（含孤立 AA）、CRC 错后恢复、len = 248 的假帧头都能重新同步。"""
    rx = FrameRx()
    assert collect(rx, b"\x01\x55\x37\xaa" + encode_frame(0x82, 3, b"resp")) == [(0x82, 3, b"resp")]
    assert rx.stats.skipped_bytes == 4

    bad = bytearray(encode_frame(0x81, 1, b"abc"))
    bad[8] ^= 0x10
    rx = FrameRx()
    assert collect(rx, bytes(bad) + encode_frame(0x81, 2, b"def")) == [(0x81, 2, b"def")]
    assert rx.stats.crc_errors == 1

    rx = FrameRx()
    fake = bytes([0xAA, 0x55, 0x01, 0x83, 0x00, 248, 0x00])
    assert collect(rx, fake + encode_frame(0x84, 5, b"opp")) == [(0x84, 5, b"opp")]
    assert rx.stats.crc_errors == 0 and rx.stats.skipped_bytes == 7


def test_parse_version_mismatch_dropped() -> None:
    """ver = 0x02 且 CRC 正确：整帧丢弃、ver_errors = 1，不当垃圾逐字节跳过。"""
    body = bytes([0x02, 0x81, 0x00, 0x01, 0x00, 0x7A])
    v2 = b"\xaa\x55" + body + struct.pack("<H", crc16_ccitt(body))
    rx = FrameRx()
    assert collect(rx, v2 + encode_frame(0x81, 1, b"ok")) == [(0x81, 1, b"ok")]
    assert (rx.stats.ver_errors, rx.stats.crc_errors, rx.stats.skipped_bytes) == (1, 0, 0)


def test_seq_gap_wrap_and_old() -> None:
    """seq 10、11、14 → 丢 2；254、255、1 → 丢 1；50、51、40 → 旧帧不计；50、51、40、52 → 旧帧不拉回期望序号，丢 0。"""
    for seqs, lost in (([10, 11, 14], 2), ([254, 255, 1], 1), ([50, 51, 40], 0), ([50, 51, 40, 52], 0)):
        rx = FrameRx()
        collect(rx, *(encode_frame(0x81, s, b"s") for s in seqs))
        assert rx.stats.lost_frames == lost, seqs


# ---- seam C：消息打包/解包 ----

def build(mid: int, v: list[int]) -> mm.Msg:
    """按协议表字段顺序，由向量里的字段值构造消息对象。

    Args:
        mid: msg_id。
        v: 字段值。

    Returns:
        消息对象。
    """
    if mid == mm.TARGETS:
        return mm.Targets(v[0], [mm.Target(*v[2 + 6 * i:8 + 6 * i]) for i in range(v[1])])
    if mid == mm.LANDMARKS:
        return mm.Landmarks(v[0], [mm.Landmark(*v[2 + 5 * i:7 + 5 * i]) for i in range(v[1])])
    cls = {mm.HEARTBEAT: mm.Heartbeat, mm.TIME_SYNC_REQ: mm.TimeSyncReq, mm.POSE: mm.Pose,
           mm.STATUS: mm.Status, mm.TIME_SYNC_RESP: mm.TimeSyncResp, mm.OPPONENT: mm.Opponent,
           mm.CLAW_CHECK: mm.ClawCheck}[mid]
    return cls(*v)


def test_msgs_golden_vectors() -> None:
    """与 C 端共用的消息向量：打包逐字节一致，解包还原出同样的对象。"""
    rs = rows("maix_msgs.txt")
    assert len(rs) >= 9
    for r in rs:
        mid, vals, payload = NAME_TO_ID[r[0]], [int(x) for x in r[1:-1]], unhex(r[-1])
        msg = build(mid, vals)
        assert mm.pack(msg) == payload, r[0]
        assert mm.unpack(mid, payload) == (mm.OK, msg), r[0]


def test_msg_unknown_and_length_rules() -> None:
    """未知 id 与 CONFIG → UNKNOWN；HEARTBEAT 6/8 字节、TARGETS n 与 len 不符、n = 31、头不够 → LEN_MISMATCH。"""
    assert mm.unpack(0x7F, bytes(4))[0] == mm.UNKNOWN
    assert mm.unpack(mm.CONFIG, bytes(4))[0] == mm.UNKNOWN
    assert mm.unpack(mm.HEARTBEAT, bytes(6))[0] == mm.LEN_MISMATCH
    assert mm.unpack(mm.HEARTBEAT, bytes(8))[0] == mm.LEN_MISMATCH
    assert mm.unpack(mm.TARGETS, bytes(4) + bytes([2]) + bytes(8))[0] == mm.LEN_MISMATCH
    assert mm.unpack(mm.LANDMARKS, bytes(4) + bytes([31]) + bytes(8 * 31))[0] == mm.LEN_MISMATCH
    assert mm.unpack(mm.TARGETS, bytes(4))[0] == mm.LEN_MISMATCH
    assert mm.unpack(mm.TARGETS, bytes(5)) == (mm.OK, mm.Targets(0, []))


# ---- seam D：时间同步 ----

def test_time_sync_cases() -> None:
    """与 C 端同一组手算用例。"""
    ts = TimeSync()
    assert ts.offset() is None
    assert ts.add(1000, 50100, 1200) and ts.offset() == 49000 and ts.last_rtt_us == 200

    ts = TimeSync()
    assert ts.add(0xFFFFFF00, 500, 100) and ts.offset() == 578 and ts.last_rtt_us == 356

    ts = TimeSync()
    for i, o in enumerate([100, 105, 98, 102, 5000]):
        ts.add(1000 * i, 1000 * i + o, 1000 * i)
    assert ts.offset() == 102

    ts = TimeSync()
    for o in (0x7FFFFFF0, 0x80000005, 0x7FFFFFFA):
        ts.add(0, o, 0)
    assert ts.offset() == 2147483642

    ts = TimeSync()
    assert not ts.add(0, 999, 20001) and ts.offset() is None and ts.rejected == 1
    assert ts.add(0, 20000, 20000) and ts.offset() == 10000

    assert cam_to_mcu(49000, 60000) == 11000
    assert cam_to_mcu(-1000, 500) == 1500
    assert cam_to_mcu(200, 100) == 0xFFFFFF9C
