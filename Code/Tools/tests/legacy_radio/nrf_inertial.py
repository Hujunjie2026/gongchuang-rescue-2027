"""PC 端选通道采样与相对航向观测。单位、车端时基和中档频率见 Docs/protocols/nrf-link.md §3.1。"""
from __future__ import annotations

import math
import time
from dataclasses import dataclass, field
from typing import TYPE_CHECKING

import nrf_msg as nm
from .nrf_diag import (CAPABILITY_ID, Diagnostics, Grid, LEASE_RENEW_S, PROFILES, STATE_WAIT_S,
                      STREAMS, U32_MASK, _subscribe, capability_issue)

if TYPE_CHECKING:
    from nrf_term import Link

STREAM_IDS = {"enc": nm.TLM_ENCODER, "tof": nm.TLM_TOF_ROW, "imu": nm.TLM_IMU, "hwt101": nm.TLM_HWT101}
FRESH_S = 0.4  # 中档最慢的完整点阵为 5 Hz，沿用双轮验收的两周期断流边界。
TURN_CDEG = 36_000  # HWT101 航向一圈，单位 0.01°。
POLL_S = 0.02  # 主线程每 20 ms 消费一次；串口独立解码。
PENDING_LIMIT = 1024  # 中档四流约 85 个记录/s，为终端阻塞预留约 12 s 后明确失败。


@dataclass
class Coverage:
    """一条通道在指定窗口内的覆盖；仅保存首尾和最大间隔，允许长时间采集。"""

    count: int = 0
    first: float = 0.0
    last: float = 0.0
    previous: tuple[int, ...] = ()
    max_gap_s: float = 0.0
    yaw_delta_cdeg: int = 0
    ambiguous: bool = False

    def add(self, mid: int, fields: tuple[int, ...], at: float) -> None:
        """添加已去重且按序的协议字段，at 为 PC 单调秒；同一实例只收一种 mid。"""
        if self.count == 0:
            self.first = at
        else:
            gap = at - self.last
            if mid != nm.TLM_TOF_ROW:
                # 接收器可能批量交付：同时看 PC 和主控的间隔，32 位主控计时允许自然回绕。
                ticks = (fields[0] - self.previous[0]) & U32_MASK
                gap = max(gap, ticks / (1000 if mid == nm.TLM_HWT101 else 1_000_000))
            self.max_gap_s = max(self.max_gap_s, gap)
            if mid == nm.TLM_HWT101:
                # 差分取最短有向弧再累计。±400 °/s 量程在 0.4 s 内不到半圈（见资料 INDEX）。
                half = TURN_CDEG // 2
                diff = (fields[1] - self.previous[1] + half) % TURN_CDEG - half
                self.ambiguous |= diff == -half  # 恰好半圈无从确定符号。
                self.yaw_delta_cdeg += diff
        self.count += 1
        self.last, self.previous = at, fields

    def covers(self, start: float, end: float) -> bool:
        """检查至少两条独立样本贯穿 [start,end]（PC 单调秒）；首尾或内部空档过大即失败。"""
        return (self.count >= 2 and self.first - start < FRESH_S and end - self.last < FRESH_S
                and self.max_gap_s < FRESH_S and not self.ambiguous)

    def yaw_text(self, valid: bool) -> str:
        """连续且至少两点时给出解缠航向差（°），缺数时输出 unavailable。"""
        return f"{self.yaw_delta_cdeg / 100:.2f}" if valid and self.count >= 2 else "unavailable"


def _sample_text(name: str, fields: tuple[int, ...], at: float, start: float, grid: Grid | None = None) -> str:
    """把单个去重样本转成一行带单位的记录；两 PC 时间均为单调秒，点阵无主控时标。"""
    prefix = f"{name} rx_ms={(at - start) * 1000:.0f}"
    if name == "imu":
        return f"{prefix} mcu_us={fields[0]} acc_mg={fields[1:4]} gyro_mdps={fields[4:7]}"
    if name == "hwt101":
        return f"{prefix} mcu_ms={fields[0]} yaw_cdeg={fields[1]} wz_mdps={fields[2]}"
    if name == "enc":
        return f"{prefix} mcu_us={fields[0]} A_counts={fields[1]} B_counts={fields[2]}"
    return f"{prefix} grid_seq={fields[0]} mm={grid}"


@dataclass
class InertialSamples:
    """保留单个双轮有界动作（最长 65.535 s）的已选惯性样本，收尾后由主线程输出。"""

    rows: dict[int, list[tuple[float, tuple[int, ...]]]] = field(default_factory=dict)

    def add(self, mid: int, fields: tuple[int, ...], now: float) -> None:
        """接收线程持锁加入已由 Diagnostics 接受的惯性字段，now 为 PC 单调秒。"""
        self.rows.setdefault(mid, []).append((now, fields))

    def report(self, start: float, end: float, now: float, streams: frozenset[str]) -> bool:
        """按 PC 秒报告动作前、起止窗和收尾的选中惯性通道；覆盖完整时返回真。"""
        passed = True
        for name in ("imu", "hwt101"):
            if name not in streams:
                continue
            mid = STREAM_IDS[name]
            rows = self.rows.get(mid, [])
            before = [(at, f) for at, f in rows if at <= start]
            during = sum(start < at <= end for at, _ in rows)
            after = sum(end < at <= now for at, _ in rows)
            # 取紧邻动作的前样本作为基线，覆盖到停车观察结束，避免基线初期收数影响判定。
            coverage = Coverage()
            drive_delta = "unavailable"
            baseline_ok = bool(before and start - before[-1][0] < FRESH_S)
            for at, fields in rows:
                print(_sample_text(name, fields, at, start))
                if at <= now and (at > start or (before and (at, fields) == before[-1])):
                    coverage.add(mid, fields, at)
                    if name == "hwt101" and start < at <= end:
                        # 更新到最后一个动作内的采样点；与收尾结束的总增量分开报告。
                        drive_delta = coverage.yaw_text(baseline_ok and coverage.covers(start, end))
            ok = bool(baseline_ok and during and after and coverage.covers(start, now))
            heading = (f" drive_yaw_delta_deg={drive_delta} yaw_delta_deg={coverage.yaw_text(ok)}"
                       if name == "hwt101" else "")
            print(f"{name} before={len(before)} during={during} after={after} "
                  f"max_gap_ms={coverage.max_gap_s*1000:.0f} covered={ok}{heading}")
            passed &= ok
        return passed


@dataclass
class CaptureSession(Diagnostics):
    """串口线程仅暂存待输出的选中通道；主线程成批取走，在锁外打印。"""

    selected: dict[int, str] = field(default_factory=dict)
    pending: list[tuple[str, float, tuple[int, ...], Grid | None]] = field(default_factory=list)
    overflow: bool = False

    def feed(self, mid: int, fields: tuple[int, ...], now: float) -> None:
        """在接收锁内处理一帧，有效时标推进或完整点阵才入队；now 为 PC 单调秒。"""
        previous = self.fresh[mid]
        super().feed(mid, fields, now)
        if mid not in self.selected or self.fresh[mid] == previous:
            return
        if len(self.pending) >= PENDING_LIMIT:
            self.overflow = True
            return
        # 点阵必须保留本帧的不可变八行快照，稍后的 Diagnostics.grid 会被下一帧替换。
        grid = self.grid if mid == nm.TLM_TOF_ROW else None
        self.pending.append((self.selected[mid], now, fields, grid))


def _capture_window(link: Link, data: CaptureSession, seconds: float, streams: frozenset[str],
                    mask: int, renew_at: float) -> bool:
    """主线程采集 seconds 秒；mask=0 仅听 HWT，其他情况按 PC 单调秒 renew_at 续租。"""
    coverage = {name: Coverage() for name in sorted(streams)}
    with link.lock:
        start = time.monotonic()
        data.selected = {STREAM_IDS[name]: name for name in streams}
    end = start + seconds
    while True:
        with link.lock:
            now = time.monotonic()
            state = data.latest.get(nm.TLM_STATE)
            recent = now - data.received.get(nm.TLM_STATE, float("-inf")) < STATE_WAIT_S
            valid = bool(state and state[1] == 0 and recent and not data.resets)
            overflow = data.overflow
            rows, data.pending = data.pending, []
        if not valid or overflow:
            print("capture aborted: output queue overflow" if overflow else "capture aborted: reset, match or stale state")
            return False
        # 窗口只根据实际收到新样本的时刻划分；USB 延迟不会变成伪造的传感器采样时刻。
        for name, at, fields, grid in rows:
            if start <= at <= end:
                coverage[name].add(STREAM_IDS[name], fields, at)
                print(_sample_text(name, fields, at, start, grid))
        if now >= end:
            break
        if mask and now >= renew_at:
            if not _subscribe(link, mask, PROFILES["mid"]):
                return False
            renew_at = now + LEASE_RENEW_S
        time.sleep(min(POLL_S, end - now))
    passed = True
    for name, samples in coverage.items():
        valid = samples.covers(start, end)
        # 首尾的接收空窗也计入报告，能区分轮询过程中长停顿和只在末尾掉线。
        gap = (max(samples.first - start, end - samples.last, samples.max_gap_s)
               if samples.count else seconds)
        heading = f" yaw_delta_deg={samples.yaw_text(valid)}" if name == "hwt101" else ""
        print(f"capture {name} samples={samples.count} covered={valid} max_gap_ms={gap*1000:.0f}{heading}")
        passed &= valid
    return passed


def run_capture(link: Link, seconds: float, streams: frozenset[str]) -> bool:
    """只读调试采集，主线程调用。seconds ∈ (0,2³¹]，streams 为非空已知通道，返回全通道覆盖结果。"""
    if type(seconds) not in (float, int) or not 0 < seconds <= 2**31 or not math.isfinite(seconds):
        raise ValueError("invalid capture duration")
    if not streams or not streams <= STREAM_IDS.keys():
        raise ValueError("invalid capture streams")
    mask = sum(STREAMS.get(name, 0) for name in streams)
    data = CaptureSession()
    subscribed = False
    with link.lock:
        link.diagnostics, link.monitor_debug_only = data, True
    try:
        # 必须取得本次会话新鲜的主控状态；不能用之前调试模式的缓存去开新租约。
        until = time.monotonic() + STATE_WAIT_S
        while True:
            with link.lock:
                state = data.latest.get(nm.TLM_STATE)
            if state is not None:
                break
            if time.monotonic() >= until:
                print("capture blocked: no fresh TLM_STATE")
                return False
            time.sleep(POLL_S)
        if state[1] != 0 or data.resets:
            print("capture blocked: match mode or reboot")
            return False
        if mask:
            # HWT101 无订阅位，每个有效样本自己证明旧/新固件是否真的在广播该通道。
            ok, _, reply = link.send_cmd(nm.PARAM_GET, CAPABILITY_ID)
            issue = capability_issue(state[1], reply if ok else None)
            if issue:
                print(f"capture blocked: {issue}")
                return False
            subscribed = True  # 订阅可能已在主控执行，即使无线 ACK 没有到达。
            if not _subscribe(link, mask, PROFILES["mid"]):
                return False
        passed = _capture_window(link, data, seconds, streams, mask, time.monotonic() + LEASE_RENEW_S)
    finally:
        try:
            # 失联、重启和比赛锁交给固件撤租；绝不向比赛车追发停订。
            with link.lock:
                state = data.latest.get(nm.TLM_STATE)
                recent = time.monotonic() - data.received.get(nm.TLM_STATE, float("-inf")) < STATE_WAIT_S
                may_stop = bool(state and state[1] == 0 and recent and not data.resets)
            stopped = not subscribed or (may_stop and _subscribe(link, 0, 0))
            if subscribed and not stopped and may_stop:
                print("capture stop unconfirmed; firmware lease expires within 3 s")
        finally:
            with link.lock:
                link.diagnostics, link.monitor_debug_only = None, False
    return passed and stopped
