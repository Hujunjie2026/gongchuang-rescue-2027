"""单轮 SLG1 离线复盘：独立构造记录页，覆盖混合类型、时标回绕和损坏输入。"""
from io import BytesIO
from pathlib import Path
import struct
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from sample_decode import BLOCK, decode, iter_events


def page(*events: tuple[int, int, bytes]) -> bytes:
    """将独立构造的事件填入一页，长度和时标按固件线格式编码。"""
    body = b"".join(struct.pack("<BBI", kind, len(data), stamp) + data for kind, stamp, data in events)
    return (b"SLG1" + struct.pack("<H", len(body)) + body).ljust(BLOCK, b"\x00")


def test_preserves_each_sample_across_pages_and_clock_wrap() -> None:
    """同值、时标回绕、整张点阵与未来未知类型均保持输入顺序。"""
    bmi = struct.pack("<6h", 4096, 0, -4096, 0, 1, -16384)
    matrix = struct.pack("<64H", *range(63), 4000)
    source = page((2, 0xffffffff, bmi), (2, 0xffffffff, bmi)) + page((3, 2, matrix), (99, 3, b"x"))
    rows = [decode(*event) for event in iter_events(BytesIO(source))]
    assert rows[0] == rows[1]
    assert rows[0]["acc_mg"] == [1000, 0, -1000]
    assert rows[0]["gyro_dps"][2] == -500
    assert rows[2]["mcu_us"] == 2 and rows[2]["zones_mm"] == (*range(63), 4000)
    assert rows[3]["raw_hex"] == "78"


@pytest.mark.parametrize("damaged", [page((7, 1, b"bad")), page()[:-1], page()[:-1] + b"x",
                                     b"SLG1\x03\x00" + bytes(BLOCK - 6)])
def test_rejects_damaged_samples(damaged: bytes) -> None:
    """已知类型错误长度、截断、填充和不完整事件头必须能定位。"""
    with pytest.raises(ValueError, match="偏移"):
        list(iter_events(BytesIO(damaged)))
