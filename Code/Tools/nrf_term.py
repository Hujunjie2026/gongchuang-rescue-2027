"""nRF 遥测终端：经 PC 端 USB nRF 收发器显示车上 telemetry 任务发来的遥测，并做链路测试（T7）。

链路与消息见 Docs/protocols/nrf-link.md：收发器把车发来的每包有效数据原样吐到串口，PC 发出的字节由它切成
31 字节一包发给车；两个方向都用与 MaixCAM2 链路相同的帧层（Code/Vision/link/maix_link.py），消息层见 nrf_msg.py。

功能：
- 默认：每秒打印一行最新的 TLM_STATE / TLM_POWER 和收帧速率，结束时打印帧层统计（按 seq 统计丢帧）。
- ``--ping N``：以 ``--ping-hz`` 发 N 个 PING，统计往返时间和丢失。
- ``--burst MS --cli COMx``：经主控命令行发 ``nrf burst MS``，统计收到的 TEST_BURST 帧，算吞吐量和丢帧。
- ``--param-get ID`` / ``--param-set ID VALUE`` / ``--drive L R``：发一条上行消息，看应答或车上的计数
  （比赛模式下除 PING 外都会被车丢弃，用来验证把关）。

**安全要点**：串口先把 DTR/RTS 设为无效再打开（serial_term.open_port，AGENTS.md 安全红线）。
收发器本身的 AT 配置本脚本不改。

用法（在 Code/Tools 下，先激活 .venv）::

    python nrf_term.py --port COM6 --seconds 30
    python nrf_term.py --port COM6 --ping 1000 --ping-hz 20
    python nrf_term.py --port COM6 --cli COM3 --burst 5000
"""

from __future__ import annotations

import argparse
import statistics
import sys
import threading
import time
from collections import Counter
from pathlib import Path

import serial

import nrf_msg as nm
from serial_term import open_port

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "Vision" / "link"))
from maix_link import SEQ_MOD, FrameRx, encode_frame  # noqa: E402

# 收发器串口波特率（AT? 回读 115200）和主控命令行波特率
RADIO_BAUD = 115200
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
        self.pongs: dict[int, int] = {}      # PING seq → RTT µs
        self.burst_idx: list[int] = []       # 收到的 TEST_BURST idx
        self.replies: list[tuple[int, tuple[int, ...]]] = []
        self.bad: int = 0                    # 解包失败（长度不符或编号未知）
        self.rx_bytes = 0
        self.tx_seq = 0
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
        self.latest[msg_id] = fields
        if msg_id == nm.PONG:
            ping_seq, pc_us, _ = fields
            self.pongs[ping_seq] = (t - pc_us) & 0xFFFFFFFF
        elif msg_id == nm.TEST_BURST:
            self.burst_idx.append(fields[0])
        elif msg_id == nm.PARAM_VALUE:
            self.replies.append((msg_id, fields))

    def send(self, msg_id: int, *fields: int) -> None:
        """发一条上行消息（帧层编码后整段写串口，收发器负责切包）。

        Args:
            msg_id: 消息编号。
            *fields: 字段值。
        """
        self.ser.write(encode_frame(msg_id, self.tx_seq, nm.pack(msg_id, *fields)))
        self.tx_seq = (self.tx_seq + 1) % SEQ_MOD

    def close(self) -> None:
        """停止后台线程。"""
        self.stop.set()
        self.thread.join(timeout=1.0)


def fmt_state(f: tuple[int, ...]) -> str:
    """把 TLM_STATE 字段排成一段文字。

    Args:
        f: (t_ms, mode, match_ms, flags, rx_frames, rx_denied, tx_fail)。

    Returns:
        文字。
    """
    t_ms, mode, match_ms, flags, rx_frames, rx_denied, tx_fail = f
    mode_s = f"MATCH {match_ms / 1000:.1f}s" if mode == 1 else "debug"
    fl = []
    if flags & nm.FLAG_SELFTEST_FAIL:
        fl.append("SELFTEST_FAIL")
    if flags & nm.FLAG_VISION_ONLINE:
        fl.append("vision")
    return (f"t={t_ms / 1000:.1f}s {mode_s} flags=[{','.join(fl)}] car_rx={rx_frames} "
            f"denied={rx_denied} car_tx_fail={tx_fail}")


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
            pw = link.latest.get(nm.TLM_POWER)
            cur = Counter(link.counts)
        rate = cur[nm.TLM_STATE] - last[nm.TLM_STATE]
        last = cur
        s = fmt_state(st) if st else "no TLM_STATE yet"
        p = f"vbat={pw[0] / 1000:.2f}V" if pw else ""
        print(f"[{rate:2d} Hz] {s} {p}")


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
    """发一条上行消息，打印收到的应答（若有）。

    Args:
        link: 链路。
        msg_id: 消息编号。
        *fields: 字段值。
    """
    link.send(msg_id, *fields)
    time.sleep(REPLY_WAIT_S)
    with link.lock:
        replies = list(link.replies)
        st = link.latest.get(nm.TLM_STATE)
    for _, (pid, status, value) in replies:
        print(f"PARAM_VALUE id={pid} status={nm.PARAM_STATUS.get(status, status)} value={value}")
    if not replies:
        print("no PARAM_VALUE reply")
    if st:
        print("latest " + fmt_state(st))


def main() -> None:
    """解析参数，打开串口，执行所选功能，最后打印帧层统计。"""
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", required=True, help="USB nRF 收发器串口")
    ap.add_argument("--cli", help="主控命令行串口（--burst 需要）")
    ap.add_argument("--seconds", type=float, default=10.0, help="默认模式的监视时长（秒）")
    ap.add_argument("--ping", type=int, help="发多少个 PING")
    ap.add_argument("--ping-hz", type=float, default=20.0, help="PING 频率")
    ap.add_argument("--burst", type=int, help="吞吐量测试时长（ms）")
    ap.add_argument("--param-get", type=int, metavar="ID")
    ap.add_argument("--param-set", type=int, nargs=2, metavar=("ID", "VALUE"))
    ap.add_argument("--drive", type=int, nargs=2, metavar=("LEFT", "RIGHT"), help="发一条 CMD_DRIVE（不会驱动电机）")
    args = ap.parse_args()

    link = Link(open_port(args.port, RADIO_BAUD))
    t0 = time.monotonic()
    try:
        if args.ping:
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


if __name__ == "__main__":
    main()
