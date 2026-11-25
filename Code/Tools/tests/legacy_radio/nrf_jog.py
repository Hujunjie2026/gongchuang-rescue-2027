"""调试模式限时双履带动作及同步采集。见 nrf-link.md 的 CMD_WHEELS/CMD_KEEP 与 T7 履带方向实测。"""

from __future__ import annotations

import time
from collections.abc import Iterable
from dataclasses import dataclass, field
from typing import TYPE_CHECKING

import nrf_msg as nm
from .nrf_diag import Diagnostics, Grid, LEASE_RENEW_S, LEASE_S, PROFILES, STATE_WAIT_S, STREAMS, U32_HALF, U32_MASK
from .nrf_inertial import Coverage, FRESH_S, STREAM_IDS, InertialSamples

if TYPE_CHECKING:
    from nrf_term import Link

MAX_DUTY = 800   # PC 双轮点动与预装路径的占空比上限，单位 ‰
MAX_MS = 65535   # 指令时限为 uint16，单位 ms
CAP_WHEELS = 0x00F1  # 参数表，版本 1 对应独立双履带及失联停车
KEEP_S = 0.15    # 保活间隔，秒
KEEP_TIMEOUT_S = 0.5  # TIM6 在最后一次有效保活后停车
BASELINE_S = 1.0  # 订阅后的等待上限，给完整点阵和两轮静止读数留出时间
TAIL_S = 1.0      # 覆盖惯性滑行及至少两个完整点阵周期
POLL_S = 0.01     # 状态等待周期，秒，采集在独立串口线程
MIN_TRAVEL_COUNTS = 64  # 取 T10 标称 64000 计数/输出轴转的千分之一，排除 T7 的几个计数抖动
REST_MIN_US = 150_000   # 中档三次计数对应约 200 ms，为时基抖动留有余量
REST_MAX_US = 400_000   # 三次采样远隔多个周期时不能据此验收停稳
DEFAULT_STREAMS = frozenset({"enc", "tof"})


def valid_wheels(left: int, right: int, duration_ms: int) -> bool:
    """检查双轮 ±800‰、1..65535 ms 或全零停车；不访问硬件。"""
    if left == right == 0:
        return duration_ms == 0
    return max(abs(left), abs(right)) <= MAX_DUTY and 1 <= duration_ms <= MAX_MS


@dataclass
class JogSamples(Diagnostics):
    """保留一次短测的新编码器样本及完整点阵，时间为 USB 接收时的 PC 单调秒。"""

    streams: frozenset[str] = DEFAULT_STREAMS
    encoders: list[tuple[float, tuple[int, ...]]] = field(default_factory=list)
    grids: list[tuple[float, int, Grid]] = field(default_factory=list)
    inertial: InertialSamples = field(default_factory=InertialSamples)

    def feed(self, mid: int, fields: tuple[int, ...], now: float) -> None:
        """串口线程持锁处理一条合法报文，只保存采样时标推进或八行收齐的记录。"""
        count = self.fresh[mid]
        super().feed(mid, fields, now)
        if self.fresh[mid] > count:
            if mid == nm.TLM_ENCODER:
                self.encoders.append((now, fields))
            elif mid == nm.TLM_TOF_ROW and "tof" in self.streams and self.grid is not None:
                self.grids.append((now, fields[0], self.grid))
            elif ((mid == nm.TLM_IMU and "imu" in self.streams)
                  or (mid == nm.TLM_HWT101 and "hwt101" in self.streams)):
                self.inertial.add(mid, fields, now)

    def ready(self, now: float) -> bool:
        """检查最近两次双轮读数是否新鲜且静止，now 为 PC 单调秒，持锁调用。"""
        return (len(self.encoders) >= 2
                and self.encoders[-2][1][1:] == self.encoders[-1][1][1:]
                and now - self.encoders[-2][0] < FRESH_S)


def _covered(name: str, samples: Iterable[tuple[float, tuple[int, ...]]], start: float, now: float) -> bool:
    """主线程验证 enc 或 tof 从起步基线到收尾的覆盖。start、now、样本接收时刻均为单调秒。"""
    coverage = Coverage()
    for at, fields in samples:
        # 只让距起步最近的基线进入连续性判断，先前等待订阅的时间不属于动作窗口。
        if at <= start:
            coverage = Coverage()
        coverage.add(STREAM_IDS[name], fields, at)
    ok = (coverage.first <= start and start - coverage.first < FRESH_S and coverage.covers(start, now))
    gap = (max(start - coverage.first, coverage.max_gap_s, now - coverage.last)
           if coverage.count else now - start)
    print(f"{name} max_gap_ms={gap*1000:.0f} covered={ok}")
    return ok


def _report(data: JogSamples, start: float, duration_ms: float, now: float, left: int, right: int,
            require_tof: bool) -> bool:
    """输出起步、指令窗口、收尾的读数；主线程对已从接收线程移交的样本验方向和停车。"""
    end = start + duration_ms / 1000
    baseline = [sample for at, sample in data.encoders if at <= start][-1]
    tail = [sample for at, sample in data.encoders if at > end]
    # 同一启动、调试模式，末尾三个新采样均相同；时标前进排除重发导致的假静止。
    state = data.latest.get(nm.TLM_STATE)
    stable = (len(tail) >= 3 and tail[-1][1:] == tail[-2][1:] == tail[-3][1:]
              and REST_MIN_US <= ((tail[-1][0] - tail[-3][0]) & U32_MASK) <= REST_MAX_US
              and now - data.encoders[-1][0] < FRESH_S)
    # 采用 int32 最短增量，以便累计编码器在运动中自然过零。
    excursions = [tuple(((curr - prev + U32_HALF) & U32_MASK) - U32_HALF
                        for prev, curr in zip(baseline[1:], sample[1:]))
                  for at, sample in data.encoders if at >= start]
    delta = excursions[-1] if excursions else (0, 0)
    wheel_ok = []
    for index, expected in enumerate((right, -left)):  # 右=A 向前为正，左=B 向前为负（T7）
        if expected:
            wheel_ok.append((delta[index] if expected > 0 else -delta[index]) >= MIN_TRAVEL_COUNTS)
        else:
            # 单轮测试中另一路即使先动后回到起点也不能算静止。
            wheel_ok.append(all(abs(d[index]) < MIN_TRAVEL_COUNTS for d in excursions))
    during_enc = sum(start < at <= end for at, _ in data.encoders)
    during_grids = [g for g in data.grids if start < g[0] <= end]
    for at, sample in data.encoders:
        print(f"enc rx_ms={(at-start)*1000:.0f} mcu_us={sample[0]} A={sample[1]} B={sample[2]}")
    continuous = _covered("enc", data.encoders, start, now)
    if require_tof:
        # 点阵没有 MCU 时间戳，分组仅表示 USB 收齐时相对于指令写出的时间。
        for label, grids in (("before", [g for g in data.grids if g[0] <= start]),
                             ("during", during_grids),
                             ("after", [g for g in data.grids if g[0] > end])):
            print(f"tof {label} complete={len(grids)}")
            # 全部记录便于回看行驶途中障碍物；段末沿用旧的 last_seq 标签兼容既有摘要。
            for index, (at, seq, grid) in enumerate(grids, 1):
                key = "last_seq" if index == len(grids) else "seq"
                print(f"tof {label} {key}={seq} rx_ms={(at-start)*1000:.0f} mm:")
                for row in grid:
                    print(" ".join(str(mm) for mm in row))
        # 点阵无车端时标，仅用完整八行收齐的接收时刻核算最大空档；残行不能弥补断流。
        grid_ok = _covered("tof", ((at, (seq,)) for at, seq, _ in data.grids), start, now)
        continuous = continuous and grid_ok
    grid_count = f" during_grids={len(during_grids)}" if require_tof else ""
    print(f"delta(A,B)={delta} wheel_ok(A,B)={tuple(wheel_ok)} encoder_rest={stable} "
          f"during_enc={during_enc}{grid_count}")
    inertial_ok = data.inertial.report(start, end, now, data.streams)
    return bool(all(wheel_ok) and stable and during_enc and continuous and inertial_ok
                and state and state[1] == 0 and not data.resets
                and now - data.received[nm.TLM_STATE] < FRESH_S
                and (not require_tof or (during_grids and data.grids[-1][0] > end
                                        and now - data.grids[-1][0] < FRESH_S)))


def _command(link: Link, left: int, right: int, duration_ms: int) -> bool:
    """主线程单次发送有效动作或停车，返回是否收到成功 ACK，超时仍有可能已动作。"""
    ok, attempts, reply = link.send_cmd(nm.CMD_WHEELS, left, right, duration_ms)
    status = nm.ACK_STATUS.get(reply[2], str(reply[2])) if reply else "unconfirmed"
    print(f"CMD_WHEELS left={left} right={right} duration_ms={duration_ms} attempts={attempts} ack={status}",
          flush=True)
    return bool(ok and reply and reply[2] == 0)


def _motion_issue(data: JogSamples, now: float) -> str | None:
    """在接收锁内检查模式与传感器新鲜度，按具体原因返回英文终端诊断；now 为单调秒。"""
    state = data.latest.get(nm.TLM_STATE)
    if data.resets:
        return "MCU rebooted"
    if state and state[1]:
        return "MCU entered match mode"
    if state and state[3] & nm.FLAG_SELFTEST_FAIL:
        return "MCU selftest failed"
    # received 只在时标推进或八行收齐时更新，连接在线但重播旧读数也会失效。
    for mid in (nm.TLM_STATE, *(STREAM_IDS[name] for name in sorted(data.streams))):
        age = now - data.received.get(mid, float("-inf"))
        if age >= FRESH_S:
            return f"stale {nm.FORMATS[mid][0]} age_ms={age*1000:.0f}"
        # 一包旧的周期广播刚抵达也有很小的 PC 年龄；至少再收到一个新时标才证明惯性流在更新。
        if mid in (nm.TLM_IMU, nm.TLM_HWT101) and data.fresh[mid] < 2:
            return f"waiting for advancing {nm.FORMATS[mid][0]}"
    return None


def _motion_ack(link: Link, mid: int, fields: tuple[int, ...], cutoff: float, start: float) -> bool:
    """在 PC 单调秒 cutoff 之前确认同序号保活或续租，分别报告超时、主控拒绝及重试成功。"""
    ok, attempts, reply = link.send_cmd(mid, *fields, deadline=cutoff)
    ident = nm.FORMATS[mid][0]
    elapsed = (time.monotonic() - start) * 1000
    if ok and reply and reply[2] == 0:
        if attempts > 1:
            print(f"{ident} ACK after {attempts} attempts at_ms={elapsed:.0f}", flush=True)
        return True
    if reply is not None:
        why = f"firmware rejected status={nm.ACK_STATUS.get(reply[2], reply[2])}"
    else:
        why = "ACK timeout" if attempts else "deadline or mode guard before transmit"
    print(f"{ident} {why} attempts={attempts} at_ms={elapsed:.0f}; awaiting onboard stop", flush=True)
    return False


def run_wheels(link: Link, left: int, right: int, duration_ms: int, *, require_tof: bool = True,
               require_streams: frozenset[str] | None = None) -> bool:
    """主线程按 ±800‰ 和 1..65535 ms 测双轮，或传三个零停车。返回整步验收结果。

    显式通道须含 enc，可选 imu、hwt101、tof。省略时沿用 require_tof 的双轮/点阵选择。
    """
    if not valid_wheels(left, right, duration_ms):
        raise ValueError("invalid CMD_WHEELS duty or duration")
    if left == right == 0:
        # 主动停车无需等待传感器上线；固件仍负责检查比赛锁。
        return _command(link, 0, 0, 0)
    streams = require_streams
    if streams is None:
        streams = DEFAULT_STREAMS if require_tof else frozenset({"enc"})
    if "enc" not in streams or not streams.issubset(STREAM_IDS):
        raise ValueError("wheel streams must include enc and may include imu, hwt101, tof")
    data = JogSamples(streams=streams)
    with link.lock:
        link.diagnostics, link.monitor_debug_only = data, True
    subscribed = False
    try:
        # 确认本次接入后的新状态，避免用上次运行的模式发命令。
        until = time.monotonic() + STATE_WAIT_S
        state = None
        while time.monotonic() < until:
            with link.lock:
                state = data.latest.get(nm.TLM_STATE)
            if state is not None:
                break
            time.sleep(POLL_S)
        if not state or state[1] != 0 or state[3] & nm.FLAG_SELFTEST_FAIL:
            print("jog blocked: no healthy debug state")
            return False
        _, _, cap = link.send_cmd(nm.PARAM_GET, CAP_WHEELS)
        if not cap or cap[1:] != (CAP_WHEELS, 0, 1):
            print("motion blocked: wheel control capability v1 unconfirmed")
            return False
        subscribed = True  # 即使订阅 ACK 丢失，固件也可能已经开启诊断流。
        # HWT101 始终独立广播，只有带订阅位的通道才加入 DIAG_SUB。
        subscription = (sum(STREAMS.get(name, 0) for name in streams), PROFILES["mid"])
        lease_tx = time.monotonic()
        ok, _, sub = link.send_cmd(nm.DIAG_SUB, *subscription)
        if not ok or not sub or sub[2] != 0:
            print("jog blocked: telemetry subscription unconfirmed")
            return False
        # 从首次发送前保守计租期，等待 ACK、重传和采集静止基线都不能延后车端到期时刻。
        renew_at = lease_tx + LEASE_RENEW_S
        until = time.monotonic() + BASELINE_S
        while True:
            now = time.monotonic()
            with link.lock:
                state = data.latest.get(nm.TLM_STATE)
                if not state or state[1] != 0 or data.resets or state[3] & nm.FLAG_SELFTEST_FAIL:
                    print("jog blocked: reset, selftest or mode change")
                    return False
                issue = _motion_issue(data, now)
                if data.ready(now) and issue is None:
                    break
            if now >= until:
                print(f"motion blocked: {issue or 'missing fresh stationary encoders'}")
                return False
            time.sleep(POLL_S)
        start = time.monotonic()
        motion_seq = link.cmd_seq  # 此 Link 的命令发送仅由主线程调用。
        confirmed = _command(link, left, right, duration_ms)
        end = start + duration_ms / 1000
        stop_by = end if confirmed else min(end, start + KEEP_TIMEOUT_S)
        deadline = stop_by + TAIL_S
        keep_at, last_keep = start + KEEP_S, start
        possible_keep = start  # 用最晚可能到车的保活时刻估算失败后的停车上界。
        control_ok = confirmed
        while time.monotonic() < deadline:
            now = time.monotonic()
            # 心跳优先于诊断续租。板上绝对时限到期后再不保活。
            need_keep = end > last_keep + KEEP_TIMEOUT_S
            if control_ok and need_keep and now < end and now >= keep_at:
                with link.lock:
                    issue = _motion_issue(data, now)
                cutoff = min(end, last_keep + KEEP_TIMEOUT_S)
                if issue is None and now < cutoff:
                    control_ok = _motion_ack(link, nm.CMD_KEEP, (motion_seq,), cutoff, start)
                    # 重复帧在主控只重发 ACK；保守地从本逻辑心跳首次发送前计下一次截止。
                    last_keep = now
                    possible_keep = min(cutoff, time.monotonic())
                else:
                    control_ok = False
                    print(f"CMD_KEEP {issue or '500 ms keepalive deadline elapsed'} at_ms={(now-start)*1000:.0f}",
                          flush=True)
                keep_at = now + KEEP_S
            # 现有租约严格覆盖收尾时，不占用半双工信道，也不因多余续租的 ACK 丢失判失败。
            need_renew = deadline >= lease_tx + LEASE_S
            if control_ok and need_renew and time.monotonic() >= renew_at:
                # 运动结束前限制续租的阻塞时间，尾窗内只需服从采集结束时刻。
                now = time.monotonic()
                cutoff = min(end, last_keep + KEEP_TIMEOUT_S) if now < end else deadline
                if now < end and end - now <= KEEP_S and end <= last_keep + KEEP_TIMEOUT_S:
                    renew_at = end  # 剩余动作已覆盖，延后至停车后续租，避免刚到车端截止时申请确认。
                else:
                    control_ok = _motion_ack(link, nm.DIAG_SUB, subscription, cutoff, start)
                    if control_ok:
                        lease_tx = now
                        renew_at = lease_tx + LEASE_RENEW_S
            if not control_ok:
                stop_by = min(end, possible_keep + KEEP_TIMEOUT_S)
                deadline = stop_by + TAIL_S
            wake_at = min(renew_at, deadline) if control_ok and need_renew else deadline
            if control_ok and end > last_keep + KEEP_TIMEOUT_S and keep_at < end:
                wake_at = min(wake_at, keep_at)
            time.sleep(max(0, wake_at - time.monotonic()))
        with link.lock:
            # 冻结此次采集。停租重试仍须检查实时模式，交给只保留最新状态的接收器。
            finished = time.monotonic()
            guard = Diagnostics(resets=data.resets)
            if nm.TLM_STATE in data.latest:
                guard.feed(nm.TLM_STATE, data.latest[nm.TLM_STATE], data.received[nm.TLM_STATE])
            link.diagnostics = guard
    finally:
        try:
            if subscribed:
                link.send_cmd(nm.DIAG_SUB, 0, 0)  # send_cmd 内重新检查比赛模式及状态新鲜度。
        finally:
            with link.lock:
                link.diagnostics, link.monitor_debug_only = None, False
    # 主线程锁外输出逐样本记录，耗时的终端 I/O 不会阻塞串口收包或推迟停租。
    print(f"stop_deadline_from_tx_ms={(stop_by-start)*1000:.0f} keep_confirmed={control_ok}")
    verified = _report(data, start, (stop_by-start)*1000, finished, left, right, "tof" in streams)
    return control_ok and verified
