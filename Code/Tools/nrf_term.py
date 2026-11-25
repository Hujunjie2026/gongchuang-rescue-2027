"""GT-24 被动监视、保存与预置路线显式启停。协议见 Docs/protocols/nrf-link.md。"""

from __future__ import annotations

import argparse
import math
import random
from contextlib import ExitStack
from typing import BinaryIO
import sys
import threading
import time
from collections import Counter
from pathlib import Path

import serial

import nrf_msg as nm
import nrf_run as nr
from nrf_diag import Diagnostics, listen_all
from serial_term import open_port

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "Vision" / "link"))
from maix_link import SEQ_MOD, FrameRx, encode_frame  # noqa: E402

# 收发器串口波特率（AT? 回读 115200）和主控命令行波特率
RADIO_BAUD = 115200
HWT_STALE_S = 0.5  # 主动遥测 20 Hz，连续十个周期没有新样本就不再显示旧航向
REPLY_WAIT_S = 0.5  # 单次等待启停回执的秒数
RETX_BACKOFF_S = (0.005, 0.025)
MAX_RETX = 5


class Link:
    """收发器串口的读写：后台线程解析车发来的帧，主线程发上行消息。"""

    def __init__(self, ser: serial.Serial, capture: BinaryIO | None = None) -> None:
        """绑定串口并启动后台读线程。

        Args:
            ser: 已打开的收发器串口。
        """
        self._ser = ser
        self.rx = FrameRx()
        self.lock = threading.Lock()
        self.counts: Counter[int] = Counter()
        self.capture = capture
        self.reader_error: OSError | None = None
        self.diagnostics: Diagnostics | None = Diagnostics()
        self.run_tag = random.randrange(256)
        self.run_cond = threading.Condition(self.lock)
        self.run_pending: tuple[int, int, int] | None = None
        self.run_reply: tuple[int, ...] | None = None
        self.bad: int = 0                    # 解包失败（长度不符或编号未知）
        self.rx_bytes = 0
        self.tx_seq = 0
        self.stop = threading.Event()
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def _run(self) -> None:
        """读到 stop 为止，把字节喂给帧解析器。"""
        try:
            while not self.stop.is_set():
                data = self._ser.read(self._ser.in_waiting or 1)
                if data:
                    # 原样保存串口输入，包括残帧，允许事后用同一帧解析器复核。
                    if self.capture is not None:
                        self.capture.write(data)
                    with self.lock:
                        self.rx_bytes += len(data)
                        self.rx.feed(data, self._on_frame)
        except OSError as exc:
            with self.run_cond:
                self.reader_error = exc
                self.run_cond.notify_all()

    def _on_frame(self, msg_id: int, seq: int, payload: bytes) -> None:
        """一个好帧：按编号解包并记账（在后台线程、持锁调用）。

        Args:
            msg_id: 消息编号。
            seq: 车的发送序号（帧层已用它统计丢帧）。
            payload: 内容。
        """
        try:
            fields = nm.unpack(msg_id, payload)
        except (KeyError, ValueError):
            self.bad += 1
            return
        self.counts[msg_id] += 1
        if msg_id == nm.RUN_RESPONSE:
            # 终态回执优先于迟到的 BUSY，不能把一次成功覆盖成失败。
            if self.run_pending == fields[:3] and (self.run_reply is None or self.run_reply[3] == 1):
                self.run_reply = fields
                self.run_cond.notify()
        elif self.diagnostics is not None:
            self.diagnostics.feed(msg_id, fields, time.monotonic())

    def run_request(self, op: int, run_id: int) -> tuple[int, bytes]:
        """显式启停一轮；主线程调用，轮号为 uint32，0 仅用于停止当前轮。"""
        if op not in (nm.PRESET_START, nm.PRESET_STOP) or not 0 <= run_id <= 0xffffffff:
            raise ValueError("无效的预置路线请求")
        if op == nm.PRESET_START and not run_id:
            raise ValueError("无线 START 需要非零轮号")
        tag = self.run_tag
        self.run_tag = (tag + 1) % 256
        payload = nm.pack(nm.RUN_REQUEST, op, tag, run_id, 0, *bytes(12))
        with self.run_cond:
            self.run_pending = op, tag, run_id
            self.run_reply = None
        try:
            for attempt in range(MAX_RETX + 1):
                if attempt:
                    time.sleep(random.uniform(*RETX_BACKOFF_S))
                with self.run_cond:
                    if self.reader_error:
                        raise self.reader_error
                    if self.run_reply is None:
                        self._ser.write(encode_frame(nm.RUN_REQUEST, self.tx_seq, payload))
                        self.tx_seq = (self.tx_seq + 1) % SEQ_MOD
                        self.run_cond.wait_for(lambda: self.run_reply is not None or self.reader_error,
                                               timeout=REPLY_WAIT_S)
                    if self.reader_error:
                        raise self.reader_error
                    reply, self.run_reply = self.run_reply, None
                if reply is None or (reply[3] == 1 and attempt < MAX_RETX):
                    continue
                if reply[3]:
                    raise nr.Rejected(op, run_id, reply[3])
                return reply[2], bytes(reply[4:])
            raise TimeoutError(f"未收到启停回执，轮号 {run_id:#010x}，执行结果未知")
        finally:
            with self.run_cond:
                self.run_pending = self.run_reply = None

    def close(self) -> None:
        """停止后台线程。"""
        self.stop.set()
        self.thread.join()


def fmt_hwt101(sample: tuple[int, ...] | None, received_s: float | None, now_s: float) -> str:
    """按 PC 单调秒数判定新鲜度；没有新样本时隐藏上次读数，返回一段终端文字。"""
    if sample is None or received_s is None:
        return "HWT101 unavailable"
    if now_s - received_s >= HWT_STALE_S:
        return "HWT101 stale"
    # 协议的 cdeg、mdps 转为角度和度/秒；sample_ms 保留原始主控时标。
    ms, yaw, wz = sample
    return f"HWT101 yaw={yaw / 100:.2f}deg wz={wz / 1000:.3f}deg/s sample_ms={ms}"


def main() -> None:
    """普通运行持续被动监听；只有显式启停选项可以写串口。"""
    ap = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    ap.add_argument("--port", help="USB 无线桥串口")
    group = ap.add_mutually_exclusive_group()
    group.add_argument("--all", action="store_true", help="被动监听全部通道（默认）")
    group.add_argument("--start-field5", "--start", action="store_true", help="启动当前固件内置路线")
    group.add_argument("--stop-run", "--stop", type=lambda s: int(s, 0), nargs="?", const=0,
                       metavar="ID", help="停止指定轮，省略轮号停止当前路线")
    group.add_argument("--decode-run", type=Path, help="离线解码已有车内日志 BIN")
    ap.add_argument("--passive", action="store_true", help="被动监听")
    ap.add_argument("--run-id", type=lambda s: int(s, 0), help="启动轮号，重试时沿用")
    ap.add_argument("--seconds", type=float, help="监听秒数；省略时持续至 Ctrl+C")
    ap.add_argument("--save", type=Path, help="新建文件，保存接收的原始无线串口字节")
    args = ap.parse_args()
    active = args.start_field5 or args.stop_run is not None
    if args.run_id is not None and (not args.start_field5 or not 1 <= args.run_id <= 0xffffffff):
        ap.error("--run-id 仅用于 START，范围 1..0xffffffff")
    if args.stop_run is not None and not 0 <= args.stop_run <= 0xffffffff:
        ap.error("STOP 轮号超出 uint32")
    if args.seconds is not None and (not math.isfinite(args.seconds) or args.seconds <= 0):
        ap.error("--seconds 须为有限正数")
    if (active or args.decode_run) and (args.passive or args.seconds is not None or args.save):
        ap.error("监听选项仅用于被动接收")
    if args.decode_run:
        if args.port:
            ap.error("--decode-run 在离线状态使用")
        try:
            print(nr.decode_csv(args.decode_run))
        except (OSError, nr.RunError) as exc:
            ap.error(str(exc))
        return
    if not args.port:
        ap.error("无线操作需要 --port")
    try:
        with ExitStack() as resources:
            capture = resources.enter_context(args.save.open("xb")) if args.save else None
            radio = open_port(args.port, RADIO_BAUD)
            resources.callback(radio.close)
            link = Link(radio, capture)
            resources.callback(link.close)
            if active:
                op = nm.PRESET_START if args.start_field5 else nm.PRESET_STOP
                run_id = (args.run_id or int(time.time())) if args.start_field5 else args.stop_run
                print(f"请求 {'START' if args.start_field5 else 'STOP'} run_id={run_id:#010x}", flush=True)
                link.run_request(op, run_id)
                print("车端已受理。预检、运行和结束原因见被动路线状态。")
            else:
                try:
                    if not listen_all(link, args.seconds):
                        raise SystemExit("监听结束，未收到新鲜状态")
                finally:
                    # 避免把序号缺口与完整收到但解包失败的数量混为一谈。
                    with link.lock:
                        stats = link.rx.stats
                        print(f"接收好帧={stats.good_frames} 序号缺口={stats.lost_frames} "
                              f"CRC错误={stats.crc_errors} 消息格式错误={link.bad}")
    except KeyboardInterrupt:
        if active:
            raise SystemExit("等待回执已中断，执行结果未知")
        print("监听已结束")
    except (OSError, nr.RunError) as exc:
        raise SystemExit(str(exc)) from exc


if __name__ == "__main__":
    main()
