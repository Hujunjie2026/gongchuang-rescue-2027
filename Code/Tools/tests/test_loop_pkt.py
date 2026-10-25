"""loop_pkt.py 的电脑端测试，与固件 tests/test_loop_pkt.c、test_crc16.c 的场景一一对应。

期望值的独立来源：两份金标准向量文件（Code/Firmware/protocol/vectors/，C 与 Python 共用），以及按格式手写的字节。
"""

from __future__ import annotations

import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from loop_pkt import MAX_PAYLOAD, LoopRx, crc16_ccitt, encode  # noqa: E402

VECTORS = Path(__file__).resolve().parents[2] / "Firmware" / "protocol" / "vectors"


def read_vectors(name: str) -> list[list[str]]:
    """读向量文件：去掉注释和空行，每行按空白拆成字段。

    Args:
        name: protocol/vectors 下的文件名。

    Returns:
        每个有效行的字段列表。
    """
    rows = []
    for line in (VECTORS / name).read_text(encoding="utf-8").splitlines():
        if line and not line.startswith("#"):
            rows.append(line.split())
    return rows


def unhex(s: str) -> bytes:
    """向量文件里的十六进制字段转字节。

    Args:
        s: 十六进制字符串，"-" 表示空数据。

    Returns:
        对应的字节串。
    """
    return b"" if s == "-" else bytes.fromhex(s)


def test_crc_check_value() -> None:
    """标准校验值："123456789" → 0x29B1。"""
    assert crc16_ccitt(b"123456789") == 0x29B1


def test_crc_golden_vectors() -> None:
    """与 C 端共用的 CRC 向量逐行一致。"""
    rows = read_vectors("crc16_ccitt_false.txt")
    assert len(rows) >= 6
    for data_hex, expect in rows:
        assert crc16_ccitt(unhex(data_hex)) == int(expect, 16), data_hex


def test_encode_golden_vectors() -> None:
    """与 C 端共用的编码向量逐字节一致。"""
    rows = read_vectors("loop_pkt.txt")
    assert len(rows) >= 4
    for seq, payload_hex, expect_hex in rows:
        assert encode(int(seq, 16), unhex(payload_hex)) == unhex(expect_hex)


def test_encode_rejects_oversize() -> None:
    """负载超过 200 字节拒绝编码。"""
    with pytest.raises(ValueError):
        encode(1, bytes(MAX_PAYLOAD + 1))


def collect(rx: LoopRx, *chunks: bytes) -> list[tuple[int, bytes]]:
    """依次喂入若干段字节。

    Args:
        rx: 解析器。
        *chunks: 要依次喂入的字节段。

    Returns:
        收到的 (seq, payload) 列表。
    """
    got: list[tuple[int, bytes]] = []
    for c in chunks:
        rx.feed(c, lambda seq, p: got.append((seq, p)))
    return got


def test_parse_single_and_split() -> None:
    """一个好包整体喂入、或拆成 1/4/剩余三段喂入，结果相同。"""
    p = encode(5, b"hello")
    assert collect(LoopRx(), p) == [(5, b"hello")]
    assert collect(LoopRx(), p[:1], p[1:5], p[5:]) == [(5, b"hello")]


def test_parse_two_in_one_feed() -> None:
    """粘包：两包一次喂入，依次交出。"""
    assert collect(LoopRx(), encode(1, b"x") + encode(2, b"yz")) == [(1, b"x"), (2, b"yz")]


def test_parse_skips_garbage() -> None:
    """开头 3 个垃圾字节 + 孤立的 5A，再接好包：好包照常解析，丢弃 4 字节。"""
    rx = LoopRx()
    assert collect(rx, b"\x11\x22\x33\x5a" + encode(9, b"ok")) == [(9, b"ok")]
    assert rx.stats.skipped_bytes == 4


def test_parse_crc_error_then_recovers() -> None:
    """改坏第一包的一个负载字节：不交出、crc_errors = 1，后面的好包照样解析。"""
    bad = bytearray(encode(1, b"abc"))
    bad[6] ^= 0x01
    rx = LoopRx()
    assert collect(rx, bytes(bad) + encode(2, b"def")) == [(2, b"def")]
    assert rx.stats.crc_errors == 1
    assert rx.stats.skipped_bytes == len(bad)


def test_parse_oversize_len_resyncs() -> None:
    """len = 201 的假帧头：立即重新同步，后面的好包不被吞掉。"""
    rx = LoopRx()
    assert collect(rx, bytes([0x5A, 0xA5, 0, 0, 201]) + encode(3, b"g")) == [(3, b"g")]
    assert rx.stats.crc_errors == 0
    assert rx.stats.skipped_bytes == 5


def test_seq_gap_and_wraparound() -> None:
    """seq 1、2、5 → 丢 2；65534、65535、1 → 只丢 0 号这一包。"""
    rx = LoopRx()
    collect(rx, *(encode(s, b"s") for s in (1, 2, 5)))
    assert rx.stats.lost_pkts == 2
    rx = LoopRx()
    collect(rx, *(encode(s, b"s") for s in (65534, 65535, 1)))
    assert rx.stats.lost_pkts == 1
    # 旧包（差 ≥ 32768）之后再来正常包：不计丢包，也不把期望序号拉回
    rx = LoopRx()
    collect(rx, *(encode(s, b"s") for s in (100, 101, 50, 102)))
    assert rx.stats.lost_pkts == 0
