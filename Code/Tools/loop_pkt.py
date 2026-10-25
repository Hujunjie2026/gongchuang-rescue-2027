"""串口回环测试包（固件命令 ``uart loop`` 的电脑端对应实现）：CRC、编码、逐字节解析与丢包统计。

与固件 Code/Firmware/protocol/loop_pkt.h、crc16.h 完全同一格式和语义，两边共用金标准向量
（Code/Firmware/protocol/vectors/*.txt，测试见 Code/Tools/tests/test_loop_pkt.py）。

包格式（小端）::

    5A A5 | seq u16 | len u8 | payload(len) | crc16 u16
    crc16 = CRC-16/CCITT-FALSE（poly 0x1021，init 0xFFFF，不反射），校验范围 seq..payload

CRC 用标准库 ``binascii.crc_hqx(data, 0xFFFF)``：它正是不反射、多项式 0x1021、初值可设的 CRC-16，
对 "123456789" 算得 0x29B1（CRC 参数目录的标准校验值），与固件里逐位实现的 crc16.c 互为独立实现。
"""

from __future__ import annotations

import binascii
import struct
from dataclasses import dataclass, field
from typing import Callable

# 帧头两字节（与 MaixCAM2 协议的 AA 55 故意不同）
SOF = b"\x5a\xa5"
# 帧头字节数
SOF_LEN = 2
# seq 字段在包内的偏移（u16 小端）
OFF_SEQ = 2
# len 字段在包内的偏移
OFF_LEN = 4
# 帧头 2 + seq 2 + len 1；也是 payload 在包内的偏移
HDR_LEN = 5
# CRC 字节数
CRC_LEN = 2
# 每包固定开销
OVERHEAD = HDR_LEN + CRC_LEN
# payload 上限（与固件 LOOP_PKT_MAX_PAYLOAD 一致），超过视为损坏
MAX_PAYLOAD = 200
# CRC-16/CCITT-FALSE 初值
CRC_INIT = 0xFFFF
# 16 位序号的模
SEQ_MOD = 0x10000
# 序号差超过一半量程视为重复/乱序的旧包，不计入丢包（与固件一致）
SEQ_HALF = 0x8000


def crc16_ccitt(data: bytes, crc: int = CRC_INIT) -> int:
    """计算 CRC-16/CCITT-FALSE。

    Args:
        data: 数据。
        crc: 初值；分段计算时传上一段的结果。

    Returns:
        0..0xFFFF 的校验值。
    """
    return binascii.crc_hqx(data, crc)


def encode(seq: int, payload: bytes) -> bytes:
    """把一包编码成字节。

    Args:
        seq: 包序号 0..65535。
        payload: 负载，0..200 字节。

    Returns:
        编码后的字节串（len(payload) + 7 字节）。

    Raises:
        ValueError: payload 超过 200 字节或 seq 超出 16 位。
    """
    if len(payload) > MAX_PAYLOAD or not 0 <= seq < SEQ_MOD:
        raise ValueError("payload 超过 200 字节或 seq 超出 0..65535")
    body = struct.pack("<HB", seq, len(payload)) + payload
    return SOF + body + struct.pack("<H", crc16_ccitt(body))


@dataclass
class RxStats:
    """接收端统计（字段含义与固件 loop_rx_stats_t 一一对应）。"""

    good_pkts: int = 0
    good_bytes: int = 0
    crc_errors: int = 0
    lost_pkts: int = 0
    skipped_bytes: int = 0


@dataclass
class LoopRx:
    """逐字节解析器：滑动窗口，坏数据只丢 1 字节后重新找帧头，所以坏包后面的好包不会被连带丢掉。"""

    stats: RxStats = field(default_factory=RxStats)
    _buf: bytearray = field(default_factory=bytearray)
    _next_seq: int | None = None

    def feed(self, data: bytes, on_pkt: Callable[[int, bytes], None] | None = None) -> None:
        """喂入一段字节，每拼出一个 CRC 正确的包就调用一次 ``on_pkt(seq, payload)``。

        Args:
            data: 收到的字节，可以是半包，也可以是多包粘在一起。
            on_pkt: 好包回调，可以为 None（只统计）。
        """
        for b in data:
            self._buf.append(b)
            self._scan(on_pkt)

    def _scan(self, on_pkt: Callable[[int, bytes], None] | None) -> None:
        """反复检查窗口开头，直到它是一个还没收齐的合法包前缀（或窗口为空）。

        Args:
            on_pkt: 好包回调 ``on_pkt(seq, payload)``，可以为 None。
        """
        buf = self._buf
        while buf:
            # 帧头不对：这个字节是垃圾
            if buf[0] != SOF[0] or (len(buf) >= SOF_LEN and buf[1] != SOF[1]):
                self._skip()
                continue
            if len(buf) < HDR_LEN:
                return
            n = buf[OFF_LEN]
            # len 超限说明这不是真的帧头
            if n > MAX_PAYLOAD:
                self._skip()
                continue
            total = n + OVERHEAD
            if len(buf) < total:
                return
            # CRC 校验范围：seq 开始到 payload 末尾；收到的 CRC 紧跟其后，小端
            body = bytes(buf[OFF_SEQ:HDR_LEN + n])
            (got,) = struct.unpack_from("<H", buf, HDR_LEN + n)
            if got != crc16_ccitt(body):
                self.stats.crc_errors += 1
                self._skip()
                continue
            # body 从 seq 开始：body[0..1] 是 seq（小端），body[2] 是 len，之后是 payload
            (seq,) = struct.unpack_from("<H", body, 0)
            self._count_seq(seq)
            self.stats.good_pkts += 1
            self.stats.good_bytes += total
            del buf[:total]
            if on_pkt is not None:
                on_pkt(seq, body[HDR_LEN - OFF_SEQ:])

    def _skip(self) -> None:
        """丢掉窗口开头 1 个字节并计入 skipped_bytes（坏数据只丢 1 字节，后面的好包仍能找到）。"""
        self.stats.skipped_bytes += 1
        del self._buf[0]

    def _count_seq(self, seq: int) -> None:
        """按与期望序号的差推算丢包（16 位回绕自动正确）。

        Args:
            seq: 刚收到的好包的序号。
        """
        if self._next_seq is None:
            self._next_seq = (seq + 1) % SEQ_MOD
            return
        gap = (seq - self._next_seq) % SEQ_MOD
        # 旧包（差 ≥ 半量程）既不计丢包，也不更新期望序号
        if gap < SEQ_HALF:
            self.stats.lost_pkts += gap
            self._next_seq = (seq + 1) % SEQ_MOD
