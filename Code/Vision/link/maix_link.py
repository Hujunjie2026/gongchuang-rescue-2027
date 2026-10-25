"""MaixCAM2 ⇄ STM32 链路的帧层：编码与逐字节解析（与固件 Code/Firmware/protocol/maix_link.c 同一规格）。

依据：Docs/protocols/maixcam-stm32.md v0.2 §2。两端共用金标准向量 Code/Firmware/protocol/vectors/maix_frames.txt。
只用标准库（struct、binascii），可在电脑和 MaixCAM2（MaixPy，CPython）上直接运行。

帧格式（小端）::

    AA 55 | ver(01) | msg_id | seq(u8) | len(u16) | payload | crc16(u16)
    crc16 = CRC-16/CCITT-FALSE，校验范围 ver..payload

CRC 用 ``binascii.crc_hqx(data, 0xFFFF)``：多项式 0x1021、不反射、初值可设，正是 CCITT-FALSE，
对 "123456789" 给出 0x29B1（CRC 参数目录的标准校验值）；与固件逐位实现的 crc16.c 互为独立实现。
"""

from __future__ import annotations

import binascii
import struct
from dataclasses import dataclass, field
from typing import Callable

SOF = b"\xaa\x55"
VER = 0x01
SOF_LEN = 2
# ver、msg_id、seq、len 在帧内的偏移
OFF_VER = 2
OFF_ID = 3
OFF_SEQ = 4
OFF_LEN = 5
# 帧头总长；也是 payload 在帧内的偏移
HDR_LEN = 7
CRC_LEN = 2
OVERHEAD = HDR_LEN + CRC_LEN
# 整帧上限 256（协议 v0.2 约定 2，含帧头与 CRC），payload 上限 247
MAX_FRAME = 256
MAX_PAYLOAD = MAX_FRAME - OVERHEAD
CRC_INIT = 0xFFFF
SEQ_MOD = 256
# 与期望序号之差 ≥ 128 视为旧帧（v0.2 约定 4）
SEQ_HALF = 128


def crc16_ccitt(data: bytes, crc: int = CRC_INIT) -> int:
    """计算 CRC-16/CCITT-FALSE。

    Args:
        data: 数据。
        crc: 初值；分段计算时传上一段的结果。

    Returns:
        0..0xFFFF 的校验值。
    """
    return binascii.crc_hqx(data, crc)


def encode_frame(msg_id: int, seq: int, payload: bytes) -> bytes:
    """把一帧编码成字节。

    Args:
        msg_id: 消息类型（协议 §3）。
        seq: 发送序号 0..255。
        payload: 消息内容，0..247 字节。

    Returns:
        帧字节（len(payload) + 9）。

    Raises:
        ValueError: payload 超过 247 字节，或 msg_id/seq 超出 8 位。
    """
    if len(payload) > MAX_PAYLOAD or not 0 <= seq < SEQ_MOD or not 0 <= msg_id < 256:
        raise ValueError("payload 超过 247 字节，或 msg_id / seq 超出 0..255")
    body = struct.pack("<BBBH", VER, msg_id, seq, len(payload)) + payload
    return SOF + body + struct.pack("<H", crc16_ccitt(body))


@dataclass
class RxStats:
    """帧层接收统计（字段与固件 maix_rx_stats_t 一一对应）。"""

    good_frames: int = 0
    crc_errors: int = 0
    ver_errors: int = 0
    lost_frames: int = 0
    skipped_bytes: int = 0


@dataclass
class FrameRx:
    """逐字节帧解析器：滑动窗口，坏数据只丢 1 字节后重新找 SOF；版本不符的帧整帧丢弃。"""

    stats: RxStats = field(default_factory=RxStats)
    _buf: bytearray = field(default_factory=bytearray)
    _next_seq: int | None = None

    def feed(self, data: bytes, on_frame: Callable[[int, int, bytes], None] | None = None) -> None:
        """喂入一段字节，每拼出一个好帧调用一次 ``on_frame(msg_id, seq, payload)``。

        Args:
            data: 收到的字节（可以是半帧，也可以是多帧粘在一起）。
            on_frame: 好帧回调，可以为 None（只统计）。
        """
        for b in data:
            self._buf.append(b)
            self._scan(on_frame)

    def _scan(self, on_frame: Callable[[int, int, bytes], None] | None) -> None:
        """反复检查窗口开头，直到它是一个还没收齐的合法帧前缀（或窗口为空）。

        Args:
            on_frame: 好帧回调，可以为 None。
        """
        buf = self._buf
        while buf:
            # SOF 两字节（第 2 字节收到了才检查）
            if buf[0] != SOF[0] or (len(buf) >= SOF_LEN and buf[1] != SOF[1]):
                self._skip()
                continue
            if len(buf) < HDR_LEN:
                return
            (n,) = struct.unpack_from("<H", buf, OFF_LEN)  # payload 长度，u16 小端
            # len 超限：不可能是真帧头（v0.2 约定 2）
            if n > MAX_PAYLOAD:
                self._skip()
                continue
            total = n + OVERHEAD
            if len(buf) < total:
                return
            body = bytes(buf[OFF_VER:HDR_LEN + n])  # CRC 校验范围：ver 到 payload 末尾
            (got,) = struct.unpack_from("<H", buf, HDR_LEN + n)  # 收到的 CRC，紧跟 payload，小端
            if got != crc16_ccitt(body):
                self.stats.crc_errors += 1
                self._skip()
                continue
            ver = buf[OFF_VER]  # 协议版本
            msg_id = buf[OFF_ID]  # 消息类型
            seq = buf[OFF_SEQ]  # 发送序号
            payload = bytes(buf[HDR_LEN:HDR_LEN + n])  # 消息内容
            del buf[:total]  # 好帧整帧移出窗口
            # CRC 正确但版本不符：整帧丢弃并计数（v0.2 约定 3）
            if ver != VER:
                self.stats.ver_errors += 1
                continue
            self._count_seq(seq)
            self.stats.good_frames += 1
            if on_frame is not None:
                on_frame(msg_id, seq, payload)

    def _skip(self) -> None:
        """丢掉窗口开头 1 个字节并计入 skipped_bytes。"""
        self.stats.skipped_bytes += 1
        del self._buf[0]

    def _count_seq(self, seq: int) -> None:
        """按与期望序号的差推算丢帧（8 位回绕自动正确）。

        Args:
            seq: 刚收到的好帧的序号。
        """
        if self._next_seq is None:
            self._next_seq = (seq + 1) % SEQ_MOD
            return
        gap = (seq - self._next_seq) % SEQ_MOD
        # 旧帧（差 ≥ 半量程）既不计丢帧，也不更新期望序号
        if gap < SEQ_HALF:
            self.stats.lost_frames += gap
            self._next_seq = (seq + 1) % SEQ_MOD
