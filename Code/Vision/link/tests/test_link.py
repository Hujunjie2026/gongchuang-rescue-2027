"""Code/Vision/link 的电脑端测试（pytest），场景与固件 tests/test_maix_link.c、test_maix_msg.c、test_time_sync.c 一一对应。

期望值的独立来源：Code/Firmware/protocol/vectors/maix_frames.txt、maix_msgs.txt、maix_parse.txt（gen_maix_vectors.py 按协议表
逐字段生成，C 与 Python 共用），以及按协议 v0.2 公式手算的数。
运行（在仓库根目录，用 Code/Tools/.venv）：``Code/Tools/.venv/Scripts/python -m pytest Code/Vision/link/tests``
"""

from __future__ import annotations

import sys
from pathlib import Path

import pytest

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

def parse_chunks(chunks_hex: str) -> list[bytes]:
    """把向量里的分段输入（各段十六进制以 | 分隔）转成字节段列表。

    Args:
        chunks_hex: 例如 ``"AA55|0181..."``。

    Returns:
        各段字节。
    """
    return [unhex(c) for c in chunks_hex.split("|")]


def parse_frames(frames_txt: str) -> list[tuple[int, int, bytes]]:
    """把向量里的期望帧（``msg_id:seq:payload`` 以 , 分隔，无帧写 -）转成列表。

    Args:
        frames_txt: 例如 ``"81:1:6162,04:2:-"``。

    Returns:
        (msg_id, seq, payload) 列表。
    """
    if frames_txt == "-":
        return []
    out = []
    for item in frames_txt.split(","):
        mid, seq, payload = item.split(":")
        out.append((int(mid, 16), int(seq), unhex(payload)))
    return out


PARSE_ROWS = rows("maix_parse.txt")


@pytest.mark.parametrize("row", PARSE_ROWS, ids=[r[0] for r in PARSE_ROWS])
def test_parse_scenarios(row: list[str]) -> None:
    """与 C 端共用的解析器场景（半帧、粘包、垃圾字节、CRC 错、len 超限、版本不符、seq 跳号/回绕/旧帧）。

    各段依次喂入一个新解析器，交出的帧与五项统计值都要与向量一致。

    Args:
        row: maix_parse.txt 的一行拆成的 8 个字段：场景名、分段输入、期望帧、
            good_frames crc_errors ver_errors lost_frames skipped_bytes。
    """
    assert len(row) == 8, row
    _, chunks_hex, frames_txt, *stats = row
    rx = FrameRx()
    got: list[tuple[int, int, bytes]] = []
    for c in parse_chunks(chunks_hex):
        rx.feed(c, lambda i, s, p: got.append((i, s, p)))
    assert got == parse_frames(frames_txt)
    s = rx.stats
    assert [s.good_frames, s.crc_errors, s.ver_errors, s.lost_frames, s.skipped_bytes] == [int(v) for v in stats]


def test_parse_vectors_present() -> None:
    """向量文件不能被意外清空：至少要有 16 个场景。"""
    assert len(PARSE_ROWS) >= 16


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
