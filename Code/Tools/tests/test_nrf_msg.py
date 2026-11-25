"""nrf_msg.py 的测试：与固件共用金标准向量 Code/Firmware/protocol/vectors/nrf_msgs.txt。

向量由 gen_nrf_vectors.py 按 nrf-link.md 字段表独立生成，不依赖 nrf_msg.py；
另外用 Code/Vision/link/maix_link.py 的帧编码 + nrf_msg.pack 重建向量里的 32 字节无线包。
"""

from __future__ import annotations

import struct
import sys
from pathlib import Path

import pytest

TOOLS = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(TOOLS))
sys.path.insert(0, str(TOOLS.parent / "Vision" / "link"))

import nrf_msg as nm  # noqa: E402
import nrf_term as term  # noqa: E402
from maix_link import encode_frame  # noqa: E402

VECTORS = TOOLS.parent / "Firmware" / "protocol" / "vectors" / "nrf_msgs.txt"

# 单轮协议的固定 22 字节向量：负相对航向的 STEP，以及非零轮号的 READ 回显。
RUN_VECTORS = [
    ("RUN_REQUEST", [2, 255, 0x12345678, 5, *bytes.fromhex("20032003a00f54f200000000")],
     bytes.fromhex("02ff785634120500000020032003a00f54f200000000")),
    ("RUN_RESPONSE", [4, 0, 0x12345678, 0, *range(15)],
     bytes.fromhex("04007856341200000102030405060708090a0b0c0d0e")),
]


def test_hwt_monitor_distinguishes_current_stale_and_absent() -> None:
    """无数据、时效内的负航向/正角速度、停止更新三种情况必须可区分。"""
    sample = (12345, -1234, 120000)
    assert "unavailable" in term.fmt_hwt101(None, None, 100.0)
    assert "yaw=-12.34deg wz=120.000deg/s" in term.fmt_hwt101(sample, 100.0, 100.05)
    expired = term.fmt_hwt101(sample, 100.0, 101.0)
    assert "stale" in expired and "yaw=" not in expired


def load() -> list[tuple[str, list[int], bytes]]:
    """读出向量文件的数据行。

    Returns:
        (名字, 字段值, 最后一列字节) 的列表。
    """
    out = []
    for line in VECTORS.read_text(encoding="utf-8").splitlines():
        if not line or line.startswith("#"):
            continue
        words = line.split()
        out.append((words[0], [int(w) for w in words[1:-1]], bytes.fromhex(words[-1])))
    return out


@pytest.mark.parametrize("name,fields,payload", [v for v in load() if v[0] != "RADIO_PKT"] + RUN_VECTORS)
def test_pack_and_unpack_match_vector(name: str, fields: list[int], payload: bytes) -> None:
    """打包结果逐字节等于向量；解包取回同样的字段值。"""
    mid = nm.IDS[name]
    assert nm.pack(mid, *fields) == payload
    assert list(nm.unpack(mid, payload)) == fields


def test_vector_count() -> None:
    """既有共享向量和两种单轮消息一起覆盖所有编号，另外保留整包校验。"""
    v = load()
    assert len(v) == 25
    assert {name for name, _, _ in v[:-1] + RUN_VECTORS} == set(nm.IDS)
    assert v[-1][0] == "RADIO_PKT"


def test_radio_packet_rebuilt_from_frame_layer() -> None:
    """CMD_ACK 经帧层编码后装进 32 字节包（第 0 字节 = 帧长，补 0），与向量一致。"""
    name, (mid, seq, *fields), pkt = load()[-1]
    assert mid == nm.CMD_ACK
    frame = encode_frame(mid, seq, nm.pack(nm.CMD_ACK, *fields))
    built = bytes([len(frame)]) + frame
    built += bytes(32 - len(built))
    assert built == pkt


def test_unpack_rejects_wrong_length() -> None:
    """长度多一个、少一个都拒绝（与固件一致）。"""
    with pytest.raises(ValueError):
        nm.unpack(nm.PING, bytes(5))
    with pytest.raises(ValueError):
        nm.unpack(nm.PING, bytes(7))


def test_every_car_message_fits_one_packet() -> None:
    """车发出的每种消息加上 9 字节帧开销都不超过 31 字节（一帧一包，丢一包只丢一帧）。"""
    for _, fmt, pad in nm.FORMATS.values():
        assert struct.calcsize(fmt) + pad + 9 <= nm.PKT_DATA_MAX


def test_diag_imu_has_no_lost_precision() -> None:
    """22 字节载荷必须保留超出 int16 范围的角速度（mdps）和负加速度（mg）。"""
    wire = bytes.fromhex("78563412 18fc 0000 e803 c0bdf0ff 00000000 40420f00")
    assert nm.unpack(nm.TLM_IMU, wire) == (0x12345678, -1000, 0, 1000, -1000000, 0, 1000000)
