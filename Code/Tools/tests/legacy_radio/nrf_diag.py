"""v0.4 的订阅、能力探测及 PING，仅用于历史模拟测试。"""
from __future__ import annotations

import time
from dataclasses import dataclass
from typing import TYPE_CHECKING

import nrf_msg as nm

if TYPE_CHECKING:
    from nrf_term import Link

from nrf_diag import Diagnostics, Grid, NAMES, STATE_WAIT_S, U32_HALF, U32_MASK

LEASE_S = 3.0  # v0.4 固件单张不续租；接收端需允许整个租期内的尾行到达
SERIAL_TAIL_S = 0.15  # USB 串口与 PC 调度收尾余量，非车端租约的一部分


STREAMS = {"imu": 1, "tof": 2, "enc": 4, "health": 8}
PROFILES = {"low": 1, "mid": 2, "high": 3, "snapshot": 4}
CAPABILITY_ID = 0x00F0
LEASE_RENEW_S = 1.5  # 固件租期 3 秒，留半个租期处理应答丢失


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
