"""nRF 遥测终端：经 PC 端 USB nRF 收发器显示车上 telemetry 任务发来的遥测，并做链路测试（T7）。

链路与消息见 Docs/protocols/nrf-link.md：收发器把车发来的每包有效数据原样吐到串口，PC 发出的字节由它切成
31 字节一包发给车；两个方向都用与 MaixCAM2 链路相同的帧层（Code/Vision/link/maix_link.py），消息层见 nrf_msg.py。

功能：
- 默认：每秒打印主控状态、HWT101 航向/角速度和收帧速率；过期航向不显示，结束时按 seq 统计丢帧。
- ``--all``：持续监听车端已广播的通道，启动前后均不发指令；仅在赛后 Ctrl+C 退出。
- ``--diag snapshot|low|mid|high|bench``：单帧点阵、持续只读诊断或逐档实测；持续模式每 1.5 秒续租。
- ``--capture SECONDS``：在调试模式静置采集，默认读取 BMI323 和 HWT101。
- ``--streams enc,imu,hwt101,tof``：为采集或运动选择通道；运动需要 enc，默认 enc,tof。
- ``--ping N``：以 ``--ping-hz`` 发 N 个 PING，统计往返时间和丢失。
- ``--wheels LEFT RIGHT MS``：在调试模式发一次限时双履带动作并同步采集，单位为 ‰、‰、ms。
- ``--jog DUTY MS``：双履带等占空比的简写。运动期间每 150 ms 确认保活。
- ``--burst MS --cli COMx``：经主控命令行发 ``nrf burst MS``，统计收到的 TEST_BURST 帧，算吞吐量和丢帧。
- ``--param-get ID`` / ``--param-set ID VALUE`` / ``--drive L R``：发一条带序号的命令，按确认重发规则等应答
  （比赛模式下除 PING 外都会被车丢弃、没有应答，用来验证把关）。
- ``--cmd-test SECONDS``：以 ``--cmd-hz`` 交替发 CMD_DRIVE(0, 0) 和 PARAM_GET，统计首发成功率、最终成功率、
  重发次数分布，用车上 TLM_STATE.cmd_exec 的增量核对「每个序号只执行一次」，同时统计遥测丢帧（E 项，T7-D）。

命令确认（nrf-link.md §5）：每条命令带 16 位命令序号，开机时从随机值开始；发出后等 ``ACK_TIMEOUT_S``（30 ms）
收不到对应序号的应答（PARAM_VALUE / CMD_ACK）就先随机等 5–25 ms 再用同一序号重发，最多重发 ``MAX_RETX`` 次。

**安全要点**：串口先把 DTR/RTS 设为无效再打开（serial_term.open_port，AGENTS.md 安全红线）。
收发器本身的 AT 配置本脚本不改。

用法（在 Code/Tools 下，先激活 .venv）::

    python nrf_term.py --port COM6 --seconds 30
    python nrf_term.py --port COM6 --ping 1000 --ping-hz 20
    python nrf_term.py --port COM6 --cli COM3 --burst 5000
"""

from __future__ import annotations

import argparse
import math
import random
import statistics
import sys
import threading
import time
from collections import Counter
from pathlib import Path

import serial

import nrf_msg as nm
from nrf_diag import Diagnostics, PROFILES, STREAMS, STATE_WAIT_S, listen_all, run_diagnostics
from nrf_inertial import run_capture
from nrf_jog import run_wheels, valid_wheels
from nrf_plan import INERTIAL_STREAMS, WHEEL_STREAMS, load_plan, parse_streams, run_plan, valid_seconds
from serial_term import open_port

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "Vision" / "link"))
from maix_link import SEQ_MOD, FrameRx, encode_frame  # noqa: E402

# 收发器串口波特率（AT? 回读 115200）和主控命令行波特率
RADIO_BAUD = 115200
HWT_STALE_S = 0.5  # 主动遥测 20 Hz，连续十个周期没有新样本就不再显示旧航向
CLI_BAUD = 115200
# 读串口的超时（秒）
READ_TIMEOUT_S = 0.01
# PING 发完后再等多久收尾（秒）
PING_TAIL_S = 0.5
# burst 结束后多等多久（秒），让最后几帧从 USB 串口里出来
BURST_TAIL_S = 0.5
# 单条上行消息等应答的时间（秒）
REPLY_WAIT_S = 0.5
# 帧层开销（maix_link：AA 55 ver id seq len16 crc16）
FRAME_OVERHEAD = 9
# 命令确认（nrf-link.md §5，用户 E 项规定）：等应答 30 ms；重发前随机等 5–25 ms（错开与车遥测的相位）；最多重发 5 次
ACK_TIMEOUT_S = 0.030
RETX_BACKOFF_S = (0.005, 0.025)
MAX_RETX = 5
MOTION_ACK_S = 0.055  # 给并行遥测与 USB 调度留 55 ms 等待确认
MOTION_CMD_BUDGET_S = 0.220  # 三次等待、两次退避共 ≤215 ms，最终受单调钟绝对截止点约束
# 命令序号是 16 位
CMD_SEQ_MOD = 65536


def now_us() -> int:
    """PC 单调时钟，µs，截成 32 位（放进 PING.pc_us，PONG 原样带回）。

    Returns:
        0..2^32−1。
    """
    return (time.perf_counter_ns() // 1000) & 0xFFFFFFFF


class Link:
    """收发器串口的读写：后台线程解析车发来的帧，主线程发上行消息。"""

    def __init__(self, ser: serial.Serial) -> None:
        """绑定串口并启动后台读线程。

        Args:
            ser: 已打开的收发器串口。
        """
        self.ser = ser
        self.rx = FrameRx()
        self.lock = threading.Lock()
        self.counts: Counter[int] = Counter()
        self.latest: dict[int, tuple[int, ...]] = {}
        self.hwt_received_s: float | None = None  # PC 单调时钟，不与主控毫秒计数直接相减
        self.diagnostics: Diagnostics | None = None
        self.monitor_debug_only = False  # 台架诊断每次重发前复核最近的启动状态。
        self.pongs: dict[int, int] = {}      # PING seq → RTT µs
        self.burst_idx: list[int] = []       # 收到的 TEST_BURST idx
        self.acks: dict[int, tuple[int, tuple[int, ...]]] = {}  # 命令序号 → (应答编号, 字段)
        self.ack_event = threading.Event()   # 收到任何应答时置位，发送方据此提前醒来
        self.bad: int = 0                    # 解包失败（长度不符或编号未知）
        self.rx_bytes = 0
        self.tx_seq = 0
        # 命令序号从随机值开始：车只记得上一条命令的序号，PC 重启后若从同一个值开始，第一条命令会被误认为重复
        self.cmd_seq = random.randrange(CMD_SEQ_MOD)
        self.stop = threading.Event()
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def _run(self) -> None:
        """读到 stop 为止，把字节喂给帧解析器。"""
        while not self.stop.is_set():
            data = self.ser.read(self.ser.in_waiting or 1)
            if data:
                with self.lock:
                    self.rx_bytes += len(data)
                    self.rx.feed(data, self._on_frame)

    def _on_frame(self, msg_id: int, seq: int, payload: bytes) -> None:
        """一个好帧：按编号解包并记账（在后台线程、持锁调用）。

        Args:
            msg_id: 消息编号。
            seq: 车的发送序号（帧层已用它统计丢帧）。
            payload: 内容。
        """
        t = now_us()
        try:
            fields = nm.unpack(msg_id, payload)
        except (KeyError, ValueError):
            self.bad += 1
            return
        self.counts[msg_id] += 1
        if msg_id == nm.TLM_HWT101:
            # 只有主控样本时标推进才刷新本地接收时间，重复帧不能让旧航向一直显示。
            prior = self.latest.get(msg_id)
            if prior is None or prior[0] != fields[0]:
                self.hwt_received_s = time.monotonic()
        self.latest[msg_id] = fields
        if self.diagnostics is not None:
            self.diagnostics.feed(msg_id, fields, time.monotonic())
        if msg_id == nm.PONG:
            ping_seq, pc_us, _ = fields
            self.pongs[ping_seq] = (t - pc_us) & 0xFFFFFFFF
        elif msg_id == nm.TEST_BURST:
            self.burst_idx.append(fields[0])
        elif msg_id in (nm.PARAM_VALUE, nm.CMD_ACK):
            self.acks[fields[0]] = (msg_id, fields)
            self.ack_event.set()

    def send(self, msg_id: int, *fields: int) -> None:
        """发一条上行消息（帧层编码后整段写串口，收发器负责切包）。

        Args:
            msg_id: 消息编号。
            *fields: 字段值。
        """
        self.ser.write(encode_frame(msg_id, self.tx_seq, nm.pack(msg_id, *fields)))
        self.tx_seq = (self.tx_seq + 1) % SEQ_MOD

    def send_cmd(self, msg_id: int, *fields: int, deadline: float | None = None) -> tuple[bool, int, tuple[int, ...] | None]:
        """发一条带序号的命令，按确认规则等应答、必要时重发（nrf-link.md §5）。

        Args:
            msg_id: 命令编号（nm.REPLY_OF 里的）。
            *fields: 除序号以外的字段值。
            deadline: PC 单调秒截止点；保活和运动中的续订最多补发两次，任何一次写入都须早于截止点。

        Returns:
            (是否收到应答, 一共发了几次 1..MAX_RETX+1, 应答字段或 None)。
        """
        seq = self.cmd_seq
        self.cmd_seq = (self.cmd_seq + 1) % CMD_SEQ_MOD
        # 一次只有一条命令在路上：之前命令迟到的应答已经没用了，清掉免得越积越多
        with self.lock:
            self.acks.clear()
        want = nm.REPLY_OF[msg_id]
        # 点动包可能已使车起步而其 ACK 丢失；同一次操作只写一次串口。
        if deadline is not None or msg_id == nm.CMD_KEEP:
            cap = time.monotonic() + MOTION_CMD_BUDGET_S
            deadline = cap if deadline is None else min(deadline, cap)
        attempts = 1 if msg_id == nm.CMD_WHEELS else (3 if deadline is not None else MAX_RETX + 1)
        ack_s = MOTION_ACK_S if deadline is not None or msg_id == nm.CMD_WHEELS else ACK_TIMEOUT_S
        ref = fields[0] if want == nm.PARAM_VALUE else msg_id
        for attempt in range(1, attempts + 1):
            # 重发前随机退避：车可能正在发遥测，换个时刻再发
            if attempt > 1:
                backoff = random.uniform(*RETX_BACKOFF_S)
                if deadline is not None:
                    backoff = min(backoff, max(0, deadline - time.monotonic()))
                time.sleep(backoff)
            with self.lock:
                self.ack_event.clear()
                # 退避时抵达的应答应直接使用，无需再发送一次。
                late = self.acks.pop(seq, None)
                if late is not None and late[0] == want and late[1][1] == ref:
                    return True, attempt - 1, late[1]
                if self.monitor_debug_only:
                    data = self.diagnostics
                    state = data.latest.get(nm.TLM_STATE) if data is not None else None
                    if (state is None or state[1] != 0 or data.resets
                            or time.monotonic() - data.received[nm.TLM_STATE] >= STATE_WAIT_S):
                        return False, attempt - 1, None
            if deadline is not None and time.monotonic() >= deadline:
                return False, attempt - 1, None
            self.send(msg_id, seq, *fields)
            t_end = time.monotonic() + ack_s
            if deadline is not None:
                t_end = min(t_end, deadline)
            while True:
                with self.lock:
                    got = self.acks.pop(seq, None)
                # 序号可能回绕：确认命令编号（或参数 ID）也要吻合，避免把别种迟到应答当成功。
                if got is not None and got[0] == want and got[1][1] == ref:
                    return True, attempt, got[1]
                left = t_end - time.monotonic()
                if left <= 0:
                    break
                self.ack_event.wait(left)
                self.ack_event.clear()
        return False, attempts, None

    def close(self) -> None:
        """停止后台线程。"""
        self.stop.set()
        self.thread.join(timeout=1.0)


def fmt_state(f: tuple[int, ...]) -> str:
    """把 TLM_STATE 字段排成一段文字。

    Args:
        f: (t_ms, mode, match_ms, flags, rx_frames, rx_denied, tx_fail, vbat_mv, v5_mv, cmd_exec)。

    Returns:
        文字。
    """
    t_ms, mode, match_ms, flags, rx_frames, rx_denied, tx_fail, vbat_mv, _v5_mv, cmd_exec = f
    mode_s = f"MATCH {match_ms / 1000:.1f}s" if mode == 1 else "debug"
    fl = []
    if flags & nm.FLAG_SELFTEST_FAIL:
        fl.append("SELFTEST_FAIL")
    if flags & nm.FLAG_VISION_ONLINE:
        fl.append("vision")
    return (f"t={t_ms / 1000:.1f}s {mode_s} flags=[{','.join(fl)}] vbat={vbat_mv / 1000:.2f}V "
            f"car_rx={rx_frames} denied={rx_denied} car_tx_fail={tx_fail} cmd_exec={cmd_exec}")


def fmt_hwt101(sample: tuple[int, ...] | None, received_s: float | None, now_s: float) -> str:
    """按 PC 单调秒数判定新鲜度；没有新样本时隐藏上次读数，返回一段终端文字。"""
    if sample is None or received_s is None:
        return "HWT101 unavailable"
    if now_s - received_s >= HWT_STALE_S:
        return "HWT101 stale"
    # 协议的 cdeg、mdps 转为角度和度/秒；sample_ms 保留原始主控时标。
    ms, yaw, wz = sample
    return f"HWT101 yaw={yaw / 100:.2f}deg wz={wz / 1000:.3f}deg/s sample_ms={ms}"


def monitor(link: Link, seconds: float) -> None:
    """每秒打印一行最新遥测。

    Args:
        link: 链路。
        seconds: 时长（秒）。
    """
    t_end = time.monotonic() + seconds
    last = Counter[int]()
    while time.monotonic() < t_end:
        time.sleep(1.0)
        with link.lock:
            st = link.latest.get(nm.TLM_STATE)
            hwt = fmt_hwt101(link.latest.get(nm.TLM_HWT101), link.hwt_received_s, time.monotonic())
            cur = Counter(link.counts)
        rate = cur[nm.TLM_STATE] - last[nm.TLM_STATE]
        last = cur
        s = fmt_state(st) if st else "no TLM_STATE yet"
        print(f"[{rate:2d} Hz] {s} | {hwt}")


def ping(link: Link, n: int, hz: float) -> None:
    """发 n 个 PING，统计往返时间和丢失。

    Args:
        link: 链路。
        n: 个数。
        hz: 发送频率。
    """
    period = 1.0 / hz
    t0 = time.monotonic()
    for i in range(n):
        link.send(nm.PING, i % 65536, now_us())
        # 按绝对时间排程，频率不受发送耗时影响
        delay = t0 + (i + 1) * period - time.monotonic()
        if delay > 0:
            time.sleep(delay)
    time.sleep(PING_TAIL_S)
    with link.lock:
        rtts = sorted(link.pongs.values())
    got = len(rtts)
    print(f"ping sent={n} pong={got} loss={(n - got) / n * 100:.2f}%")
    if rtts:
        p95 = rtts[min(len(rtts) - 1, int(len(rtts) * 0.95))]
        print(f"rtt_us min={rtts[0]} avg={statistics.mean(rtts):.0f} p95={p95} max={rtts[-1]}")


def burst(link: Link, cli_port: str, ms: int) -> None:
    """经命令行触发 nrf burst，统计 PC 收到的 TEST_BURST 帧。

    Args:
        link: 链路。
        cli_port: 主控命令行串口。
        ms: 时长（ms）。
    """
    cli = open_port(cli_port, CLI_BAUD)
    try:
        cli.reset_input_buffer()
        cli.write(f"nrf burst {ms}\r\n".encode("ascii"))
        # 等主控做完并打印统计
        time.sleep(ms / 1000 + BURST_TAIL_S + 0.5)
        out = cli.read(cli.in_waiting or 1).decode(errors="replace")
    finally:
        cli.close()
    car = {}
    for tok in out.split():
        if "=" in tok:
            k, v = tok.split("=", 1)
            if v.isdigit():
                car[k] = int(v)
    with link.lock:
        idx = list(link.burst_idx)
    sent, ok, car_ms = car.get("burst_sent", 0), car.get("burst_ok", 0), car.get("burst_ms", 0)
    got = len(set(idx))
    print(f"car: sent={sent} acked={ok} ms={car_ms}")
    if sent and car_ms:
        payload = nm.PKT_DATA_MAX - FRAME_OVERHEAD
        print(f"pc: received={got} loss_vs_sent={(sent - got) / sent * 100:.2f}% "
              f"loss_vs_acked={(ok - got) / max(ok, 1) * 100:.2f}%")
        print(f"throughput: {got / (car_ms / 1000):.0f} frames/s = "
              f"{got * payload / (car_ms / 1000) / 1000:.1f} kB/s payload, "
              f"{got * nm.PKT_DATA_MAX / (car_ms / 1000) / 1000:.1f} kB/s on serial")


def one_shot(link: Link, msg_id: int, *fields: int) -> None:
    """发一条带序号的命令（按确认规则重发），打印应答。

    Args:
        link: 链路。
        msg_id: 命令编号。
        *fields: 除序号以外的字段值。
    """
    ok, attempts, reply = link.send_cmd(msg_id, *fields)
    time.sleep(REPLY_WAIT_S)
    with link.lock:
        st = link.latest.get(nm.TLM_STATE)
    if not ok or reply is None:
        print(f"no reply after {attempts} attempts")
    elif nm.REPLY_OF[msg_id] == nm.PARAM_VALUE:
        seq, pid, status, value = reply
        print(f"PARAM_VALUE seq={seq} id={pid} status={nm.PARAM_STATUS.get(status, status)} value={value} "
              f"attempts={attempts}")
    else:
        seq, mid, status = reply
        print(f"CMD_ACK seq={seq} msg=0x{mid:02X} status={nm.ACK_STATUS.get(status, status)} attempts={attempts}")
    if st:
        print("latest " + fmt_state(st))


def cmd_test(link: Link, seconds: float, hz: float) -> None:
    """命令可靠性测试：交替发 CMD_DRIVE(0, 0) 和 PARAM_GET，统计成功率并核对车上只执行一次。

    CMD_DRIVE 在本批固件里不接执行器（只计数并回 CMD_ACK「未实现」），速度又是 0，不会让车动。

    Args:
        link: 链路。
        seconds: 时长（秒）。
        hz: 命令频率（每条命令从发出到确认结束后，按绝对时间排下一条）。
    """
    # 等第一包遥测，记下车上执行计数的起点
    t_wait = time.monotonic() + 2.0
    while time.monotonic() < t_wait:
        with link.lock:
            st0 = link.latest.get(nm.TLM_STATE)
            n_state0 = link.counts[nm.TLM_STATE]
        if st0:
            break
        time.sleep(0.05)
    if not st0:
        print("cmd-test: no TLM_STATE from car, abort")
        return
    exec0 = st0[9]
    frames0 = link.rx.stats.good_frames + link.rx.stats.lost_frames
    lost0 = link.rx.stats.lost_frames

    attempts_hist: Counter[int] = Counter()
    sent = ok_total = 0
    period = 1.0 / hz
    t0 = time.monotonic()
    i = 0
    # 交替两种命令；PARAM_GET 轮流读 1..4 号参数
    while time.monotonic() - t0 < seconds:
        if i % 2 == 0:
            ok, att, _ = link.send_cmd(nm.CMD_DRIVE, 0, 0)
        else:
            ok, att, _ = link.send_cmd(nm.PARAM_GET, 1 + (i // 2) % 4)
        sent += 1
        if ok:
            ok_total += 1
            attempts_hist[att] += 1
        else:
            attempts_hist[0] += 1
        i += 1
        delay = t0 + i * period - time.monotonic()
        if delay > 0:
            time.sleep(delay)
    # 等最后几包遥测带回最新的 cmd_exec
    time.sleep(0.5)
    dt = time.monotonic() - t0
    with link.lock:
        st1 = link.latest.get(nm.TLM_STATE)
        n_state = link.counts[nm.TLM_STATE] - n_state0
    exec_delta = (st1[9] - exec0) % 65536 if st1 else -1
    frames = link.rx.stats.good_frames + link.rx.stats.lost_frames - frames0
    lost = link.rx.stats.lost_frames - lost0
    first = attempts_hist[1]
    print(f"cmd sent={sent} first_try_ok={first} ({first / sent * 100:.3f}%) "
          f"final_ok={ok_total} ({ok_total / sent * 100:.3f}%) failed={sent - ok_total}")
    print("attempts histogram: " + " ".join(f"{k if k else 'fail'}:{v}" for k, v in sorted(attempts_hist.items())))
    print(f"car cmd_exec delta={exec_delta} (expect {sent} = every distinct seq executed exactly once; "
          f"fewer = car never saw a command, more = executed twice)")
    print(f"car->pc frames={frames} lost_by_seq={lost} ({lost / frames * 100 if frames else 0:.3f}%) "
          f"TLM_STATE={n_state} ({n_state / dt:.1f}/s) in {dt:.0f}s")


def main() -> None:
    """解析参数，打开串口，执行所选功能，最后打印帧层统计。"""
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", required=True, help="USB nRF 收发器串口")
    ap.add_argument("--cli", help="主控命令行串口（--burst 需要）")
    ap.add_argument("--seconds", type=float, help="时长（秒）；--all 默认持续监听，其他功能默认 10 秒")
    ap.add_argument("--diag", choices=(*PROFILES, "bench"), help="完整点阵快照、分档持续读取或逐档测量")
    ap.add_argument("--all", action="store_true", help="显示全部已广播的数据，从打开串口起只接收")
    ap.add_argument("--passive", action="store_true", help="兼容旧命令；--all 已经全程只接收")
    ap.add_argument("--streams", help="逗号分隔；采集/运动可选 enc,tof,imu,hwt101，--diag 可选 imu,tof,enc,health")
    ap.add_argument("--ping", type=int, help="发多少个 PING")
    ap.add_argument("--ping-hz", type=float, default=20.0, help="PING 频率")
    ap.add_argument("--burst", type=int, help="吞吐量测试时长（ms）")
    ap.add_argument("--param-get", type=int, metavar="ID")
    ap.add_argument("--param-set", type=int, nargs=2, metavar=("ID", "VALUE"))
    ap.add_argument("--drive", type=int, nargs=2, metavar=("LEFT", "RIGHT"), help="发一条 CMD_DRIVE（不会驱动电机）")
    motion = ap.add_mutually_exclusive_group()
    motion.add_argument("--capture", type=float, metavar="SECONDS",
                        help="调试模式只读采集指定秒数，默认 imu,hwt101")
    motion.add_argument("--jog", type=int, nargs=2, metavar=("PERMILLE", "MS"),
                        help="两履带等占空比的 --wheels 简写，0 0 停车")
    motion.add_argument("--wheels", type=int, nargs=3, metavar=("LEFT", "RIGHT", "MS"),
                        help="两履带独立占空比 ±300‰，1..65535 ms，或 0 0 0 停车")
    motion.add_argument("--plan", type=Path, metavar="FILE", help="运行经完整校验的多步骤无线测试文件")
    ap.add_argument("--cmd-test", type=float, metavar="SECONDS", help="命令可靠性测试时长（秒）")
    ap.add_argument("--cmd-hz", type=float, default=10.0, help="命令可靠性测试的命令频率")
    args = ap.parse_args()
    listen_seconds = args.seconds
    if args.seconds is None:
        args.seconds = 10.0
    wheels = (args.jog[0], *args.jog) if args.jog is not None else args.wheels
    if wheels is not None or args.plan is not None or args.capture is not None:
        if wheels is not None and not valid_wheels(*wheels):
            ap.error("左右履带范围为 ±300‰，时限 1..65535 ms；双履带均为零时只接受 0 ms")
        if args.all or args.passive or any(v is not None for v in (args.diag, args.ping,
                args.burst, args.cli, args.param_get, args.param_set, args.drive, args.cmd_test)):
            ap.error("运动、采集或测试计划不能与其他命令或监视模式混用")
    if args.capture is not None and not valid_seconds(args.capture):
        ap.error("--capture 秒数须在 (0, 2³¹] 内")
    if args.passive and not args.all:
        ap.error("--passive 只能配合 --all")
    if args.all and any(v is not None for v in (args.diag, args.streams, args.ping, args.burst,
                                                 args.cli, args.param_get, args.param_set, args.drive, args.cmd_test)):
        ap.error("--all 不能与其他命令或流筛选混用")
    if not math.isfinite(args.seconds) or args.seconds <= 0:
        ap.error("--seconds 需为有限正数")
    if args.diag and any(v is not None for v in
                         (args.ping, args.burst, args.param_get, args.param_set, args.drive, args.cmd_test)):
        ap.error("--diag 不能和其他命令混用")
    supplied = [s.strip() for s in args.streams.split(",")] if args.streams is not None else None
    if wheels is not None or args.capture is not None:
        defaults = WHEEL_STREAMS if wheels is not None else INERTIAL_STREAMS
        try:
            selected = parse_streams(defaults if supplied is None else supplied, motion=wheels is not None)
        except ValueError as exc:
            ap.error(str(exc))
    elif args.diag:
        # HWT101 由车端主动发送，不占诊断订阅位；保留原诊断模式的掩码与默认值。
        names = set(STREAMS if supplied is None else supplied)
        if not names <= STREAMS.keys() or (supplied is not None and args.diag == "snapshot" and names != {"tof"}):
            ap.error("--diag --streams 允许 imu,tof,enc,health，snapshot 仅允许 tof")
        mask = STREAMS["tof"] if args.diag == "snapshot" else sum(STREAMS[s] for s in names)
    elif supplied is not None:
        ap.error("--streams 需要与 --diag、--capture、--wheels 或 --jog 配合使用")
    if args.plan is not None:
        try:
            steps = load_plan(args.plan)
        except (ValueError, OSError) as exc:
            ap.error(str(exc))
    link = Link(open_port(args.port, RADIO_BAUD))
    t0 = time.monotonic()
    success = True
    try:
        if args.plan is not None:
            success = run_plan(link, steps)
        elif args.capture is not None:
            success = run_capture(link, args.capture, selected)
        elif wheels is not None:
            success = run_wheels(link, *wheels, require_streams=selected)
        elif args.all:
            try:
                success = listen_all(link, listen_seconds)
            except KeyboardInterrupt:
                print("监听已结束")
        elif args.diag:
            success = run_diagnostics(link, args.diag, mask, args.seconds)
        elif args.ping:
            ping(link, args.ping, args.ping_hz)
        elif args.burst:
            if not args.cli:
                ap.error("--burst 需要 --cli")
            burst(link, args.cli, args.burst)
        elif args.param_get is not None:
            one_shot(link, nm.PARAM_GET, args.param_get)
        elif args.param_set:
            one_shot(link, nm.PARAM_SET, *args.param_set)
        elif args.drive:
            one_shot(link, nm.CMD_DRIVE, *args.drive)
        elif args.cmd_test:
            cmd_test(link, args.cmd_test, args.cmd_hz)
        else:
            monitor(link, args.seconds)
    finally:
        link.close()
        link.ser.close()
    dt = time.monotonic() - t0
    s = link.rx.stats
    total = s.good_frames + s.lost_frames
    print(f"frames good={s.good_frames} lost_by_seq={s.lost_frames} "
          f"({s.lost_frames / total * 100 if total else 0:.2f}%) crc_err={s.crc_errors} "
          f"skipped={s.skipped_bytes} bad_msg={link.bad} in {dt:.1f}s; by type "
          + " ".join(f"{nm.FORMATS[k][0]}={v}" for k, v in sorted(link.counts.items())))
    if not success:
        raise SystemExit(2)


if __name__ == "__main__":
    main()
