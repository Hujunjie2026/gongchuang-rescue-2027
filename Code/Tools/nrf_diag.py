"""nRF v0.5 被动遥测：按传感器序号重组点阵并统计实际交付，见 Docs/protocols/nrf-link.md。"""

from __future__ import annotations

import time
from collections import Counter
from dataclasses import dataclass, field
from typing import TYPE_CHECKING

import nrf_msg as nm

if TYPE_CHECKING:
    from nrf_term import Link

ROWS = 8
U32_MASK = 0xFFFFFFFF
U32_HALF = 1 << 31
Grid = tuple[tuple[int, ...], ...]
ROW_TTL_S = 0.75  # 八行跨静默窗口仍给足时间；超时明确报残帧


def _advances(value: int, previous: int) -> bool:
    """判断 32 位计数（含自然回绕）是否前进；相同、倒退或相差半圈不算新样本。"""
    return 0 < ((value - previous) & U32_MASK) < U32_HALF


@dataclass
class RowReceiver:
    """只缓存一个帧号，重复或残缺的行永远不作为新图；不从采样帧号跳变推算无线丢帧。"""

    seq: int | None = None
    rows: dict[int, tuple[int, ...]] = field(default_factory=dict)
    complete: int = 0
    partial: int = 0
    missing_rows: int = 0
    duplicate: int = 0
    late: int = 0
    invalid: int = 0
    first_at: float = 0.0
    closed: bool = False
    ttl_s: float = ROW_TTL_S

    def discard(self) -> None:
        """关闭未完成帧，按缺失行数记账；已关闭帧重复调用无副作用。"""
        if self.rows and not self.closed:
            self.partial += 1
            self.missing_rows += ROWS - len(self.rows)
        self.rows.clear()
        self.closed = True

    def feed(self, seq: int, row: int, cells: tuple[int, ...], now: float) -> Grid | None:
        """输入一行（mm），now 是单调秒；只在收齐八个不同行的那次返回行优先矩阵。"""
        self.expire(now)
        if not 0 <= row < ROWS or len(cells) != ROWS:
            self.invalid += 1
            return None
        if seq != self.seq:
            if self.seq is not None and not _advances(seq, self.seq):
                self.late += 1
                return None
            self.discard()
            self.seq, self.closed, self.first_at = seq, False, now
        if self.closed or row in self.rows:
            self.duplicate += 1
            return None
        self.rows[row] = cells
        if len(self.rows) == ROWS:
            self.complete += 1
            self.closed = True
            return tuple(self.rows[i] for i in range(ROWS))
        return None

    def expire(self, now: float) -> None:
        """未收齐且距离首行已达截止时间就记为残帧（单调秒）；迟到尾行不使其复活。"""
        if self.rows and not self.closed and now - self.first_at >= self.ttl_s:
            self.discard()


NAMES = {nm.TLM_ROUTE: "route", nm.TLM_DTS: "dts", nm.TLM_STATE: "state", nm.TLM_IMU: "imu", nm.TLM_TOF_ROW: "tof_grid",
         nm.TLM_ENCODER: "enc", nm.TLM_HEALTH: "health", nm.TLM_WDG: "wdg",
         nm.TLM_HWT101: "hwt101"}
STATE_WAIT_S = 2.0   # 基础状态超过 2 秒视为过期
WDG_TASKS = ("telemetry", "vision", "imu", "tof", "heartbeat", "test")


@dataclass
class Diagnostics:
    """本次监听的接收结果；读写都由 Link.lock 保护，年龄使用 PC 单调时钟。"""

    tof: RowReceiver = field(default_factory=RowReceiver)
    grid: Grid | None = None
    latest: dict[int, tuple[int, ...]] = field(default_factory=dict)
    received: dict[int, float] = field(default_factory=dict)
    fresh: Counter[int] = field(default_factory=Counter)
    resets: int = 0
    previous_encoder: tuple[int, ...] | None = None  # 上一个有效时标，差分求轮速
    max_state_gap: float = 0.0

    def feed(self, mid: int, fields: tuple[int, ...], now: float) -> None:
        """接收已通过 CRC 和长度检查的消息；同一采样时刻只计一次（now 单位秒）。"""
        if mid not in NAMES:
            return
        last = self.latest.get(mid)
        if mid == nm.TLM_STATE and last is not None:
            self.max_state_gap = max(self.max_state_gap, now - self.received[mid])
            # 锁存后的 1→0 必经复位，即使断链很久、新 uptime 已超过旧值也能识别。
            reboot = (last[1] == 1 and fields[1] == 0) or (fields[0] != last[0] and not _advances(fields[0], last[0]))
            if reboot or fields[1] != last[1]:
                # 清除前一模式的残行、速度基准和样本；回绕不算重启，调试转比赛也不算重启。
                self.resets += int(reboot)
                self.tof.discard()
                self.tof.seq, self.grid = None, None
                self.latest.clear()
                self.received.clear()
                self.previous_encoder = None
                last = None
        if mid == nm.TLM_TOF_ROW:
            grid = self.tof.feed(fields[0], fields[1], fields[2:], now)
            if grid is None:
                return
            self.grid = grid
        elif last is not None and not _advances(fields[0], last[0]):
            return
        if mid == nm.TLM_ENCODER:
            self.previous_encoder = last
        self.latest[mid] = fields
        self.received[mid] = now
        self.fresh[mid] += 1

    def readings(self, now: float) -> list[str]:
        """格式化最新样本及 PC 距上次新样本的时间；只在请求实时显示时持锁调用。"""
        lines = []
        for mid in (nm.TLM_IMU, nm.TLM_ENCODER, nm.TLM_HEALTH, nm.TLM_WDG):
            f = self.latest.get(mid)
            if f is None:
                continue
            age = (now - self.received[mid]) * 1000
            if mid == nm.TLM_IMU:
                reading = f"sample_us={f[0]} acc_mg={f[1:4]} gyro_mdps={f[4:7]}"
            elif mid == nm.TLM_ENCODER:
                reading = f"sample_us={f[0]} motor_A_counts={f[1]} motor_B_counts={f[2]}"
            elif mid == nm.TLM_HEALTH:
                ages = ",".join(str(v) if v != 0xffff else "unknown" for v in f[4:6])
                reading = (f"t_ms={f[0]} online(imu,tof)=({bool(f[1] & 1)},{bool(f[1] & 2)}) "
                           f"errors(imu,tof)={f[2:4]} age_ms(imu,tof)=({ages})")
            else:
                reading = "age_ms " + " ".join(
                    f"{name}={v if v != 0xffff else 'off'}" for name, v in zip(WDG_TASKS, f[1:]))
            lines.append(f"{NAMES[mid]} last_new_ms_ago={age:.0f} {reading}")
        if self.grid is not None:
            stamp = self.latest[nm.TLM_TOF_ROW][0]
            age = (now - self.received[nm.TLM_TOF_ROW]) * 1000
            lines.append(f"tof_grid seq={stamp} last_new_ms_ago={age:.0f} mm:")
            lines.extend(" ".join(f"{mm:5d}" for mm in row) for row in self.grid)
        return lines


def listen_all(link: Link, seconds: float | None) -> bool:
    """监听指定正秒数，None 表示直到人工退出；限时结束时返回状态是否新鲜。主线程只收不发。"""
    from device_view import render_devices

    data = link.diagnostics or Diagnostics()
    deadline = None if seconds is None else time.monotonic() + seconds
    with link.lock:
        link.diagnostics = data
    try:
        while True:
            if getattr(link, "reader_error", None):
                raise OSError(str(link.reader_error))
            now = time.monotonic()
            with link.lock:
                data.tof.expire(now)
                lines = render_devices(data, now)
                last = data.received.get(nm.TLM_STATE, float("-inf"))
            print("\n".join(lines), flush=True)
            if deadline is not None and now >= deadline:
                return now - last < STATE_WAIT_S
            time.sleep(1.0 if deadline is None else min(1.0, deadline - now))
    finally:
        with link.lock:
            link.diagnostics = None
        print(f"listener state_samples={data.fresh[nm.TLM_STATE]} "
              f"max_state_gap_ms={data.max_state_gap * 1000:.0f} observed_reboots={data.resets}")


def run_all(link: Link, seconds: float) -> bool:
    """兼容现有监视调用；开发态和比赛态都使用同一被动接收路径。"""
    return listen_all(link, seconds)
