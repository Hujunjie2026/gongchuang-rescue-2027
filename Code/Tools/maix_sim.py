"""电脑经 MIXHUB 串口 A 扮演 MaixCAM2，与主控的 vision_link 任务按协议双向收发，统计丢帧、往返延迟和时钟偏差。

用的是视觉端的协议实现 Code/Vision/link（maix_link、maix_msg），所以这个测试同时验证了 Python 实现与固件 C 实现
在真实链路上互通。协议见 Docs/protocols/maixcam-stm32.md v0.2，结果写进 Docs/tests/measurement-guide.md T12-B。

过程：
1. 经核心板 COM 口（CH340，命令行）发 ``vlink on``、``vlink reset``，主控开始发 HEARTBEAT 10 Hz、TIME_SYNC_REQ 1 Hz、
   POSE 50 Hz；
2. 本脚本按协议频率发 STATUS 10 Hz、TARGETS 30 Hz、OPPONENT 30 Hz、LANDMARKS 10 Hz、CLAW_CHECK 20 Hz；
   收到 TIME_SYNC_REQ 立刻回 TIME_SYNC_RESP（cam_us 取收到请求那一刻的电脑时钟，协议 v0.2 §4）；
3. 运行指定时间后，经命令行读主控的 ``vlink`` 统计（前后各一次，用两次的偏移之差算时钟漂移），两个方向分别给出结果。

**安全要点**：两个串口都先把 DTR/RTS 设为无效再打开（serial_term.open_port，AGENTS.md 安全红线）。

用法（在 Code/Tools 下，先激活 .venv）::

    python maix_sim.py --cli COM3 --data COM5 --seconds 60
"""

from __future__ import annotations

import argparse
import sys
import threading
import time
from pathlib import Path

import serial

from serial_term import LINE_ENDING, open_port

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "Vision" / "link"))
import maix_msg as mm  # noqa: E402
from maix_link import SEQ_MOD, FrameRx, encode_frame  # noqa: E402
from time_sync import to_i32  # noqa: E402

# 命令行口与数据口波特率（固件 README §1.2、§1.8）
CLI_BAUD = 115200
DATA_BAUD = 921600
# 视觉端各消息的发送周期（秒），协议 §3
PERIODS_S = {mm.STATUS: 0.1, mm.TARGETS: 1 / 30, mm.OPPONENT: 1 / 30, mm.LANDMARKS: 0.1, mm.CLAW_CHECK: 0.05}
# 主控各消息的标称频率（Hz），用来估算应收帧数
MCU_RATES_HZ = {mm.HEARTBEAT: 10, mm.TIME_SYNC_REQ: 1, mm.POSE: 50}
# 第一次读主控统计的时刻（秒）：让时间同步先积累几个样本
EARLY_QUERY_S = 5.0
# 读数据口的超时（秒）
READ_TIMEOUT_S = 0.005
# 等命令行回复的超时（秒）
CLI_TIMEOUT_S = 2.0
# 停止发送后再收一会儿（秒），让最后几帧到达
TAIL_S = 0.3
# 发送循环每轮的休眠（秒）：各消息周期最短 33 ms，1 ms 的步长让发送时刻误差不超过 1 ms
SEND_STEP_S = 0.001
# 等接收线程退出的最长时间（秒）：它每 READ_TIMEOUT_S 检查一次退出标志
JOIN_TIMEOUT_S = 1.0
# 1 s = 1e6 µs；ppm = 1e-6
US_PER_S = 1_000_000
PPM = 1_000_000
U32 = 1 << 32


def now_us() -> int:
    """电脑单调时钟，µs，截成 u32（扮演 MaixCAM2 的本地时钟）。"""
    return (time.perf_counter_ns() // 1000) % U32


class Sim:
    """MaixCAM2 模拟器：一个接收线程（含即时应答时间同步）+ 主线程定时发送，共用一个发送锁和序号。"""

    def __init__(self, data: serial.Serial) -> None:
        """准备收发状态。

        Args:
            data: 已打开的数据串口（MIXHUB 串口 A）。
        """
        self.data = data
        self.rx = FrameRx()
        self.tx_lock = threading.Lock()
        self.seq = 0
        self.sent: dict[int, int] = {k: 0 for k in PERIODS_S} | {mm.TIME_SYNC_RESP: 0}
        self.got: dict[int, int] = {k: 0 for k in MCU_RATES_HZ}
        self.bad_payload = 0
        self.stop = threading.Event()
        # 最后读主控统计之前关掉：此后收到的 TIME_SYNC_REQ 不再应答，
        # 否则查询期间发出的应答不在主控统计里，会被误判为「主控少收了一帧」
        self.answer = True

    def send(self, msg: mm.Msg) -> None:
        """打包并发送一条消息（线程安全；序号所有消息共用，协议 v0.2 约定 4）。

        Args:
            msg: 消息对象。
        """
        mid = mm.msg_id_of(msg)
        with self.tx_lock:
            self.data.write(encode_frame(mid, self.seq, mm.pack(msg)))
            self.seq = (self.seq + 1) % SEQ_MOD
            self.sent[mid] += 1

    def on_frame(self, mid: int, seq: int, payload: bytes) -> None:
        """收到主控的一帧：计数；TIME_SYNC_REQ 立刻应答。

        Args:
            mid: msg_id。
            seq: 主控的发送序号（帧层已统计丢帧）。
            payload: 消息内容。
        """
        t_rx = now_us()  # 尽量早取：这就是协议 v0.2 §4 规定的「收到请求那一刻」
        res, msg = mm.unpack(mid, payload)
        if res != mm.OK:
            self.bad_payload += 1
            return
        if mid in self.got:
            self.got[mid] += 1
        if mid == mm.TIME_SYNC_REQ and self.answer:
            self.send(mm.TimeSyncResp(msg.mcu_us, t_rx))

    def rx_loop(self) -> None:
        """接收线程：读到 stop 为止，退出前把剩余字节读完。"""
        while not self.stop.is_set():
            self.rx.feed(self.data.read(self.data.in_waiting or 1), self.on_frame)
        self.rx.feed(self.data.read(self.data.in_waiting), self.on_frame)

    def make(self, mid: int, t: int) -> mm.Msg:
        """按类型造一条内容合理的视觉消息（数值只为验证链路，不代表真实检测）。

        Args:
            mid: msg_id。
            t: 相机时钟 µs。

        Returns:
            消息对象。
        """
        if mid == mm.STATUS:
            return mm.Status(1, 1, 30, 15, 0)
        if mid == mm.TARGETS:
            return mm.Targets(t, [mm.Target(0, 1, 400, 120, 230, 0), mm.Target(3, 2, 650, -80, 199, 0),
                                  mm.Target(2, 3, 900, 300, 180, 0)])
        if mid == mm.OPPONENT:
            return mm.Opponent(t, 1, 800, -200, 150, -50, 9000, 200)
        if mid == mm.LANDMARKS:
            return mm.Landmarks(t, [mm.Landmark(4, 1200, 0, -9000, 180), mm.Landmark(1, 2500, 900, 4500, 150)])
        return mm.ClawCheck(t, 2, 1, 0, 0, 0, 1, 250)


class Cli:
    """命令行口按行读写；一次读到的多行不会丢。"""

    def __init__(self, ser: serial.Serial) -> None:
        """绑定串口，缓冲为空。

        Args:
            ser: 命令行串口（CH340）。
        """
        self.ser = ser
        self.buf = b""

    def query(self, cmd: str, last_key: bytes) -> dict[str, int]:
        """发一条命令，收集回复里所有 key=整数 字段，直到出现含 last_key 的行或超时。

        Args:
            cmd: 命令。
            last_key: 回复最后一行里一定有的内容（例如 b"vlink sync"）。

        Returns:
            字段名 → 值；同名字段以「行首第二个词.字段名」区分（如 "frames.good"）。
        """
        self.buf = b""
        self.ser.reset_input_buffer()
        self.ser.write(LINE_ENDING + cmd.encode() + LINE_ENDING)
        out: dict[str, int] = {}
        deadline = time.monotonic() + CLI_TIMEOUT_S
        while time.monotonic() < deadline:
            self.buf += self.ser.read(self.ser.in_waiting or 1)
            while b"\n" in self.buf:
                line, self.buf = self.buf.split(b"\n", 1)
                words = line.decode("ascii", errors="replace").split()
                if len(words) < 2 or words[0] != "vlink":
                    continue
                for w in words[2:]:
                    if "=" in w:
                        k, v = w.split("=", 1)
                        if v.lstrip("-").isdigit():
                            out[f"{words[1]}.{k}"] = int(v)
                if last_key in line:
                    return out
        return out


def main() -> int:
    """运行模拟并打印结果。

    Returns:
        0：两个方向都零丢帧、零错误，且时间同步有效；1：有丢帧或错误；2：串口或命令行失败。
    """
    ap = argparse.ArgumentParser(description="电脑扮演 MaixCAM2，与主控 vision_link 双向收发并统计")
    ap.add_argument("--cli", required=True, help="核心板命令行串口（CH340），例如 COM3")
    ap.add_argument("--data", required=True, help="MIXHUB 串口 A，例如 COM5")
    ap.add_argument("--baud", type=int, default=DATA_BAUD, help="数据口波特率，默认 921600")
    ap.add_argument("--seconds", type=float, default=60.0, help="运行时间（秒）")
    args = ap.parse_args()

    try:
        cli_ser = open_port(args.cli, CLI_BAUD)
        data = open_port(args.data, args.baud)
    except serial.SerialException as exc:
        print(f"[maix_sim] 打不开串口：{exc}", file=sys.stderr)
        return 2
    data.timeout = READ_TIMEOUT_S

    with cli_ser, data:
        cli = Cli(cli_ser)
        if not cli.query("vlink on", b"vlink sync"):
            print("[maix_sim] 主控没有回 vlink 统计（固件太旧或命令行没响应）", file=sys.stderr)
            return 2
        data.reset_input_buffer()
        cli.query("vlink reset", b"vlink sync")
        sim = Sim(data)
        rx_thread = threading.Thread(target=sim.rx_loop, daemon=True)
        rx_thread.start()

        # 主线程按各自周期发送；早期读一次主控统计（用于算时钟漂移）
        t0 = time.monotonic()
        nxt = {mid: t0 for mid in PERIODS_S}
        early: dict[str, int] = {}
        t_early = 0.0
        while (t := time.monotonic()) - t0 < args.seconds:
            for mid, period in PERIODS_S.items():
                if t >= nxt[mid]:
                    sim.send(sim.make(mid, now_us()))
                    nxt[mid] += period
            if not early and t - t0 >= EARLY_QUERY_S:
                t_early = time.monotonic()
                early = cli.query("vlink", b"vlink sync")
            time.sleep(SEND_STEP_S)
        elapsed = time.monotonic() - t0
        # 结尾顺序：停止应答 → 等在途帧到达 → 读主控统计 → 再收一会儿（主控在查询后还会继续发）→ 停止接收。
        # 这样「电脑发出的」都在主控统计里，「主控统计里发出的」也都有机会被电脑收到
        sim.answer = False
        time.sleep(TAIL_S)
        t_end = time.monotonic()
        mcu = cli.query("vlink", b"vlink sync")
        time.sleep(TAIL_S)
        sim.stop.set()
        rx_thread.join(timeout=JOIN_TIMEOUT_S)

    if not mcu:
        print("[maix_sim] 没读到主控统计", file=sys.stderr)
        return 2

    # ---- 视觉 → 主控 ----
    sent_total = sum(sim.sent.values())
    names = {mm.STATUS: "status", mm.TIME_SYNC_RESP: "resp", mm.TARGETS: "targets", mm.OPPONENT: "opponent",
             mm.LANDMARKS: "landmarks", mm.CLAW_CHECK: "claw"}
    got_mcu = {mid: mcu.get(f"rx.{n}", 0) for mid, n in names.items()}
    up_missing = sent_total - sum(got_mcu.values())
    up_lost = mcu.get("frames.lost", 0)
    up_err = sum(mcu.get(f"frames.{k}", 0) for k in ("crc_err", "ver_err")) + mcu.get("frames.unknown", 0) \
        + mcu.get("frames.len_mismatch", 0)
    print(f"[maix_sim] 运行 {elapsed:.1f} s，数据口 {args.baud} bps")
    print(f"  视觉 → 主控：发出 {sent_total} 帧（" + "，".join(f"{names[m]} {sim.sent[m]}" for m in names) + "）")
    print(f"    主控收到 {sum(got_mcu.values())} 帧，缺 {up_missing}，按 seq 丢帧 {up_lost}"
          f"（{100.0 * up_lost / max(sent_total, 1):.3f}%），CRC/版本/未知/长度错 {up_err}")

    # ---- 主控 → 视觉 ----
    st = sim.rx.stats
    # 主控统计里的发送数 ≤ 电脑收到数（查询之后主控还在发）；反过来就说明尾部有帧丢了，seq 看不出来
    down_missing = max(0, mcu.get("tx.frames", 0) - st.good_frames)
    expect = {m: hz * elapsed for m, hz in MCU_RATES_HZ.items()}
    print(f"  主控 → 视觉：主控发出 {mcu.get('tx.frames', 0)} 帧（失败 {mcu.get('tx.fail', 0)}），电脑收到 {st.good_frames} 帧"
          f"（HEARTBEAT {sim.got[mm.HEARTBEAT]}/≈{expect[mm.HEARTBEAT]:.0f}，"
          f"POSE {sim.got[mm.POSE]}/≈{expect[mm.POSE]:.0f}，REQ {sim.got[mm.TIME_SYNC_REQ]}/≈{expect[mm.TIME_SYNC_REQ]:.0f}）")
    print(f"    主控发出但电脑没收到 {down_missing} 帧；按 seq 丢帧 {st.lost_frames}（{100.0 * st.lost_frames / max(st.good_frames + st.lost_frames, 1):.3f}%），"
          f"CRC 错 {st.crc_errors}，版本错 {st.ver_errors}，丢弃字节 {st.skipped_bytes}，解包失败 {sim.bad_payload}")

    # ---- 时间同步 ----
    print(f"  往返延迟（主控测）：样本 {mcu.get('sync.accepted', 0)}（RTT > 20 ms 丢弃 {mcu.get('sync.rejected', 0)}），"
          f"最小 {mcu.get('sync.rtt_min', 0)} µs，平均 {mcu.get('sync.rtt_avg', 0)} µs，最大 {mcu.get('sync.rtt_max', 0)} µs")
    drift_ppm = None
    if early.get("sync.offset_valid") and mcu.get("sync.offset_valid"):
        # 两次偏移之差（按 32 位补码，跨回绕也对）÷ 间隔 = 两边时钟的速率差
        d_off = to_i32(mcu["sync.offset_us"] - early["sync.offset_us"])
        drift_ppm = d_off / ((t_end - t_early) * US_PER_S) * PPM
        print(f"  时钟偏移 offset（电脑 − 主控）：{mcu['sync.offset_us']} µs；"
              f"{t_end - t_early:.1f} s 内变化 {d_off} µs → 两边时钟速率差约 {drift_ppm:+.1f} ppm")
    else:
        print("  时间同步无效（没有被接受的样本）")

    # 判定与 T12-B 一致：两个方向不缺帧、不丢帧、零错误；时间同步样本全部被接受（RTT ≤ 20 ms）
    ok = (up_missing == 0 and up_lost == 0 and up_err == 0 and down_missing == 0 and st.lost_frames == 0
          and st.crc_errors == 0 and st.ver_errors == 0 and mcu.get("tx.fail", 0) == 0
          and sim.bad_payload == 0 and drift_ppm is not None and mcu.get("sync.rejected", 0) == 0)
    print("[maix_sim] " + ("通过：两个方向零丢帧、零错误，时间同步有效" if ok else "未通过"))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
