"""nRF v0.4 只读诊断：按传感器序号重组点阵并统计实际交付，见 Docs/protocols/nrf-link.md。"""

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
LEASE_S = 3.0  # v0.4 固件单张不续租；接收端需允许整个租期内的尾行到达
SERIAL_TAIL_S = 0.15  # USB 串口与 PC 调度收尾余量，非车端租约的一部分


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


STREAMS = {"imu": 1, "tof": 2, "enc": 4, "health": 8}
PROFILES = {"low": 1, "mid": 2, "high": 3, "snapshot": 4}
NAMES = {nm.TLM_STATE: "state", nm.TLM_IMU: "imu", nm.TLM_TOF_ROW: "tof_grid",
         nm.TLM_ENCODER: "enc", nm.TLM_HEALTH: "health", nm.TLM_WDG: "wdg",
         nm.TLM_HWT101: "hwt101"}
CAPABILITY_ID = 0x00F0
LEASE_RENEW_S = 1.5  # 固件租期 3 秒，留半个租期处理应答丢失
STATE_WAIT_S = 2.0   # 连续 2 秒没有基础状态时无法确定是否允许请求
WDG_TASKS = ("telemetry", "vision", "imu", "tof", "heartbeat", "test")


@dataclass
class Diagnostics:
    """一次订阅的接收结果；读写都由 Link.lock 保护，年龄使用 PC 单调时钟。"""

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


def capability_issue(mode: int, reply: tuple[int, ...] | None) -> str | None:
    """由新鲜的 TLM_STATE.mode 和本次能力查询应答区分比赛、旧固件及链路失败。"""
    if mode != 0:
        return "match mode"
    if reply is None:
        return "no capability reply; link or firmware unconfirmed"
    _, pid, status, value = reply
    if pid == CAPABILITY_ID and status == 1:
        return "legacy firmware (unknown capability parameter)"
    if (pid, status, value) != (CAPABILITY_ID, 0, 4):
        return f"unsupported capability id={pid} status={status} value={value}"
    return None


@dataclass
class CommandDelivery:
    """同一档已有的首订、续租、停订结果；一次逻辑命令可能多次无线发送。"""

    sent: int = 0
    confirmed: int = 0
    first_try_ok: int = 0
    attempts_total: int = 0

    def record(self, confirmed: bool, attempts: int) -> None:
        """记录该命令是否收到成功 ACK，及实际总发送次数（含失败的各次发送）。"""
        self.sent += 1
        self.confirmed += int(confirmed)
        self.first_try_ok += int(confirmed and attempts == 1)
        self.attempts_total += attempts


def _subscribe(link: Link, mask: int, profile: int, delivery: CommandDelivery | None = None) -> bool:
    """发诊断命令（mask 为流位，profile 0..4）；可累计确认结果，不增加测试流量。"""
    ok, attempts, reply = link.send_cmd(nm.DIAG_SUB, mask, profile)
    confirmed = ok and reply is not None and reply[2] == 0
    if delivery is not None:
        delivery.record(confirmed, attempts)
    if confirmed:
        return True
    with link.lock:
        state = link.latest.get(nm.TLM_STATE)
    reason = ("match mode" if state and state[1] else
              f"status={reply[2]}" if reply is not None else f"no ACK after {attempts} attempts")
    print(f"diag profile={profile} {reason}")
    return False


def _profile(link: Link, name: str, mask: int, seconds: float, bench: bool,
             ping_base: int) -> tuple[bool, bool]:
    """运行一个档位，返回（收到所有选中流，允许继续比较）。基准每 0.5 秒发只读 PING。"""
    d = Diagnostics()
    if name == "snapshot":
        d.tof.ttl_s = LEASE_S + SERIAL_TAIL_S
    with link.lock:
        # 每档单独计数，保留发出订阅到 ACK 返回期间可能先到的流数据。
        link.diagnostics = d
        initial = link.rx.stats
        good0, lost0, crc0, bytes0 = initial.good_frames, initial.lost_frames, initial.crc_errors, link.rx_bytes
        start = time.monotonic()
        base = link.latest[nm.TLM_STATE]
        d.latest[nm.TLM_STATE], d.received[nm.TLM_STATE] = base, start
        tx_fail0 = base[6]
        link.pongs.clear()
    renew, report, probe = start + LEASE_RENEW_S, start + 1.0, start
    ping_sent = 0
    stop_ok = False
    delivery = CommandDelivery()
    try:
        if not _subscribe(link, mask, PROFILES[name], delivery):
            return False, False
        deadline = start + seconds
        if name == "snapshot":
            deadline = min(deadline, time.monotonic() + LEASE_S + SERIAL_TAIL_S)
        while True:
            now = time.monotonic()
            with link.lock:
                d.tof.expire(now)
                state = d.latest.get(nm.TLM_STATE)
                if d.resets or (state is not None and state[1] != 0):
                    print("diag aborted: reboot or match mode; request a new session")
                    return False, False
                # 无状态的尾段不能被当作有效持续读数；终端断连后不得继续自动续租。
                if now - d.received.get(nm.TLM_STATE, start) >= STATE_WAIT_S:
                    print("diag aborted: no recent TLM_STATE")
                    return False, False
                done = name == "snapshot" and d.grid is not None
                readings = d.readings(now) if not bench and (done or now >= min(deadline, report)) else []
            if done or now >= min(deadline, report):
                for line in readings:
                    print(line)
                report = now + 1.0
            if done or now >= deadline:
                break
            if name != "snapshot" and now >= renew:
                if not _subscribe(link, mask, PROFILES[name], delivery):
                    return False, False
                renew = now + LEASE_RENEW_S
            if bench and now >= probe:
                link.send(nm.PING, (ping_base + ping_sent) & 0xFFFF, (time.perf_counter_ns() // 1000) & U32_MASK)
                ping_sent += 1
                probe = now + 0.5
            time.sleep(0.01)
        with link.lock:
            # 结束边界截断的点阵单列在 inflight；不将正常停订造成的不完整算作链路丢失。
            dt = max(now - start, 1e-6)
            if name == "snapshot" and d.grid is None:
                d.tof.discard()
            inflight = 0 if d.tof.closed else len(d.tof.rows)
            stats = link.rx.stats
            good, lost, crc, nbytes = (stats.good_frames - good0, stats.lost_frames - lost0,
                                        stats.crc_errors - crc0, link.rx_bytes - bytes0)
            rates = " ".join(f"{label}={d.fresh[mid]/dt:.2f}" for mid, label in NAMES.items())
            gap = max(d.max_state_gap, now - d.received.get(nm.TLM_STATE, start))
            if d.fresh[nm.TLM_STATE] == 0:
                tx_fail = "n/a"
            else:
                # 状态里的累计值只有 16 位；同一启动周期内允许过零回绕。
                tx_fail = str((d.latest[nm.TLM_STATE][6] - tx_fail0) & 0xffff)
            print(f"profile={name} seconds={dt:.2f} new_Hz {rates} state_max_gap_ms={gap*1000:.0f}")
            print(f"tof complete={d.tof.complete} partial={d.tof.partial} missing_rows={d.tof.missing_rows} "
                  f"duplicate={d.tof.duplicate} late={d.tof.late} invalid={d.tof.invalid} inflight_rows={inflight}")
            print(f"serial_bytes_s={nbytes/dt:.0f} frames_good={good} "
                  f"car_tx_fail_delta={tx_fail} lost_by_seq={lost} crc={crc}")
            requested = ((1, nm.TLM_IMU), (2, nm.TLM_TOF_ROW), (4, nm.TLM_ENCODER),
                         (8, nm.TLM_HEALTH), (8, nm.TLM_WDG))
            missing = [NAMES[mid] for bit, mid in requested if mask & bit and not d.fresh[mid]]
    finally:
        # 即使首包 ACK 丢失，车也可能已经开了流；退出尽力停订，失联时固件租期会自然归零。
        with link.lock:
            link.diagnostics = None
            last = link.latest.get(nm.TLM_STATE)
        if last is None or last[1] == 0:
            stop_ok = _subscribe(link, 0, 0, delivery)
            if not stop_ok:
                print("stop unconfirmed; firmware lease expires in at most 3 s")
        # 失败或提前中止也保留该档结果；建链阶段的能力探测与清租不计入任何档。
        print(f"profile={name} diag_cmd sent={delivery.sent} confirmed={delivery.confirmed} "
              f"first_try_ok={delivery.first_try_ok} attempts_total={delivery.attempts_total} "
              f"failed={delivery.sent - delivery.confirmed}")
    if bench:
        # 等最后一个 PING 的回程，不把这段时间并入刚才取得的采样速率。
        time.sleep(0.1)
        with link.lock:
            rtts = sorted(v for seq, v in link.pongs.items() if (seq - ping_base) % 65536 < ping_sent)
        p95 = rtts[(95 * len(rtts) + 99) // 100 - 1] if rtts else None
        print(f"ping sent={ping_sent} pong={len(rtts)} rtt_p95_us={p95 if p95 is not None else 'n/a'}")
    if missing:
        print(f"no new requested samples: {','.join(missing)}; compare connected streams with --streams")
    return stop_ok and not missing, stop_ok


def run_diagnostics(link: Link, profile: str, mask: int, seconds: float) -> bool:
    """在线适配 v0.4；读取能力项后按指定档位测量。seconds 为每档最长秒数，仅由主线程调用。"""
    wait_until = time.monotonic() + STATE_WAIT_S
    while True:
        with link.lock:
            state = link.latest.get(nm.TLM_STATE)
        if state is not None:
            break
        if time.monotonic() >= wait_until:
            print("no TLM_STATE; link unconfirmed")
            return False
        time.sleep(0.01)
    if state[1] != 0:
        print("match mode: diagnostics unavailable")
        return False
    _, _, reply = link.send_cmd(nm.PARAM_GET, CAPABILITY_ID)
    with link.lock:
        state = link.latest[nm.TLM_STATE]
    issue = capability_issue(state[1], reply)
    if issue:
        print(issue)
        return False
    # 清空可能由其他终端留下的租约；确认后才核算本次订阅的数据。
    if not _subscribe(link, 0, 0):
        return False
    bench = profile == "bench"
    names = ",".join(k for k, bit in STREAMS.items() if mask & bit)
    print(f"requested_streams={names} mask=0x{mask:02x}; rates below measure received data only")
    if bench and mask != sum(STREAMS.values()):
        print("selected-stream comparison only; this is not a full-load capacity test")
    ok = True
    for index, name in enumerate(("low", "mid", "high") if bench else (profile,)):
        with link.lock:
            if link.latest[nm.TLM_STATE][1] != 0:
                print("match mode: diagnostics unavailable")
                return False
        success, can_continue = _profile(link, name, mask, seconds, bench, index * 20000)
        ok = ok and success
        if not can_continue:
            # 无数据仍有测量价值，但断链、清租失败或重启都不应继续加负载。
            break
    return ok


def listen_all(link: Link, seconds: float | None) -> bool:
    """监听指定正秒数，None 表示直到人工退出；限时结束时返回状态是否新鲜。主线程只收不发。"""
    from device_view import render_devices

    data = Diagnostics()
    deadline = None if seconds is None else time.monotonic() + seconds
    with link.lock:
        link.diagnostics = data
    try:
        while True:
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
    """台架计划专用：在启动前订阅诊断，seconds 为正秒数；启动后不再发上行。"""
    from device_view import render_devices

    data = Diagnostics()
    with link.lock:
        link.diagnostics = data
        link.monitor_debug_only = True
    ready_until = time.monotonic() + STATE_WAIT_S
    deadline = None
    next_report = next_renew = 0.0
    started = subscribed = stopped = False
    try:
        while True:
            now = time.monotonic()
            with link.lock:
                state = data.latest.get(nm.TLM_STATE)
                stamp = data.received.get(nm.TLM_STATE)
                data.tof.expire(now)
                reset = data.resets != 0
            if state is None or stamp is None:
                if now >= ready_until:
                    print("no fresh TLM_STATE; link unconfirmed")
                    return False
                time.sleep(0.01)
                continue
            if reset or now - stamp >= STATE_WAIT_S:
                print("monitor stopped: reboot or no recent TLM_STATE")
                return False
            if deadline is None:
                deadline = now + seconds
            if state[1] != 0:
                # 比赛锁不可在本次启动中退出；固件负责撤销旧租约，PC 不再发停订。
                subscribed = False
            elif not started:
                _, _, reply = link.send_cmd(nm.PARAM_GET, CAPABILITY_ID)
                with link.lock:
                    mode = data.latest[nm.TLM_STATE][1]
                if mode != 0:
                    continue
                issue = capability_issue(mode, reply)
                if issue:
                    print(issue)
                    return False
                started = True
            if state[1] == 0 and now < deadline and now >= next_renew:
                # ACK 丢失时车上也可能已订阅，因此在发送前记账，退出时尽力停订。
                subscribed = True
                if not _subscribe(link, sum(STREAMS.values()), PROFILES["mid"]):
                    with link.lock:
                        if data.latest[nm.TLM_STATE][1] != 0:
                            continue
                    return False
                next_renew = time.monotonic() + LEASE_RENEW_S
            if now >= next_report or now >= deadline:
                with link.lock:
                    lines = render_devices(data, time.monotonic())
                print("\n".join(lines), flush=True)
                next_report = now + 1.0
            if now >= deadline:
                # 调试订阅即使所有外接传感器未装，主控仍能回传硬件计数器/健康报文；
                # 已有订阅确认但全程只有状态广播，不应算作已收到诊断数据。
                if subscribed:
                    with link.lock:
                        delivered = any(data.fresh[mid] for mid in (nm.TLM_IMU, nm.TLM_TOF_ROW,
                                        nm.TLM_ENCODER, nm.TLM_HEALTH, nm.TLM_WDG))
                    if not delivered:
                        print("subscription acknowledged, but no diagnostic sample received")
                        return False
                break
            time.sleep(0.02)
    finally:
        try:
            with link.lock:
                state = data.latest.get(nm.TLM_STATE)
                fresh = time.monotonic() - data.received.get(nm.TLM_STATE, float("-inf")) < STATE_WAIT_S
            # 断链时让车上 3 秒租约自然到期，不能依据旧的调试模式继续发包。
            stopped = not subscribed or bool(state and fresh and not data.resets
                                              and (state[1] != 0 or _subscribe(link, 0, 0)))
        finally:
            with link.lock:
                link.diagnostics = None
                link.monitor_debug_only = False
    return stopped
