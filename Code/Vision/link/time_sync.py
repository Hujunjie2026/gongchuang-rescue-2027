"""MaixCAM2 ⇄ STM32 时钟偏移估计（与固件 protocol/time_sync.c 同一算法，原理见那份文件头）。

依据：Docs/protocols/maixcam-stm32.md v0.2 §4：RTT = t_resp − t_req，offset = cam_us − (t_req + RTT/2)，
「相机时钟 − STM32 时钟」；滑动中位数平滑，RTT 过大的样本丢弃。所有差值按 32 位无符号相减再解释为有符号数。
"""

from __future__ import annotations

from dataclasses import dataclass, field

U32 = 1 << 32
# 滑动中位数窗口（个样本）
WINDOW = 9
# 接受样本的最大往返时间（µs），与固件 TIME_SYNC_MAX_RTT_US 一致
MAX_RTT_US = 20000


def to_i32(v: int) -> int:
    """把任意整数按 32 位补码解释为有符号数。

    Args:
        v: 整数。

    Returns:
        −2^31..2^31−1。
    """
    v %= U32
    return v - U32 if v >= U32 // 2 else v


@dataclass
class TimeSync:
    """偏移估计器。"""

    offsets: list[int] = field(default_factory=list)
    last_rtt_us: int = 0
    accepted: int = 0
    rejected: int = 0

    def add(self, t_req: int, cam_us: int, t_resp: int) -> bool:
        """加入一组请求/应答时间戳。

        Args:
            t_req: STM32 发请求的时刻 µs（u32）。
            cam_us: 相机收到请求时刻的本地时钟 µs（u32）。
            t_resp: STM32 收到应答的时刻 µs（u32）。

        Returns:
            样本被接受返回 True；RTT 超过 20 ms 被丢弃返回 False。
        """
        rtt = (t_resp - t_req) % U32
        self.last_rtt_us = rtt
        if rtt > MAX_RTT_US:
            self.rejected += 1
            return False
        t_mid = (t_req + rtt // 2) % U32
        self.offsets = (self.offsets + [to_i32(cam_us - t_mid)])[-WINDOW:]
        self.accepted += 1
        return True

    def offset(self) -> int | None:
        """当前偏移估计（窗口内样本的中位数），µs；还没有样本返回 None。

        以最新样本为参考取相对差再排序，偏移跨 ±2^31 时也正确；偶数个样本取中间两个里较小的。
        """
        if not self.offsets:
            return None
        ref = self.offsets[-1]
        d = sorted(to_i32(o - ref) for o in self.offsets)
        return to_i32(ref + d[(len(d) - 1) // 2])


def cam_to_mcu(offset_us: int, cam_us: int) -> int:
    """把相机时刻换算成 STM32 时刻：t_mcu = cam_us − offset（u32 回绕）。

    Args:
        offset_us: 偏移 µs。
        cam_us: 相机时钟 µs。

    Returns:
        STM32 时钟 µs（0..2^32−1）。
    """
    return (cam_us - offset_us) % U32
