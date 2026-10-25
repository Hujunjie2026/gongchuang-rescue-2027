"""串口双向收发压力测试的电脑端：经 MIXHUB 串口 A 与主控 USART2 同时互发带 CRC 的随机数据包。

流程：
1. 经核心板 COM 口（CH340，命令行）发 ``uart loop 2 <bytes> <rounds>``，等主控打印 ``uart loop start``；
2. 本脚本在数据口（MIXHUB 串口 A，CH342）上发 rounds 个包，同时后台线程接收主控发来的包并校验；
3. 主控发完、收完后打印两行 ``uart loop done ...``、``uart loop errs ...``（key=value），本脚本解析它们，
   两个方向各自给出结果。

两个方向的判定：丢字节数 = 发送方发出的字节数 − 接收方 CRC 正确的字节数；错误数 = CRC 错 + 驱动层错误。
包格式与解析器见 loop_pkt.py（与固件 protocol/loop_pkt.c 同格式，共用金标准向量）。

**安全要点**：两个串口都先把 DTR/RTS 设为无效再打开（serial_term.open_port，AGENTS.md 安全红线）。

用法（在 Code/Tools 下，先激活 .venv）::

    python uart_loop.py --cli COM3 --data COM5 --bytes 200 --rounds 5000    # 约 103 万字节每个方向
"""

from __future__ import annotations

import argparse
import os
import sys
import threading
import time

import serial

from loop_pkt import OVERHEAD, SEQ_MOD, LoopRx, encode
from serial_term import LINE_ENDING, open_port

# 命令行口波特率（固件 USART1，README §1.2）
CLI_BAUD = 115200
# 数据口默认波特率（USART2，README §1.8）
DATA_BAUD = 921600
# 等主控回 "uart loop start" 的最长时间（秒）
START_TIMEOUT_S = 3.0
# 每次写入数据口的包数：攒一批再写，减少 Python 调用开销；一批 20 × 207 B ≈ 4 KB，约 45 ms 发完
WRITE_BATCH = 20
# 主控「空闲 1 s 即结束」之外再留的余量（秒），用于等它打印结果
DONE_MARGIN_S = 10.0
# 读数据口的超时（秒）：后台线程每 0.05 s 检查一次是否该退出
READ_TIMEOUT_S = 0.05
# 主控打印结果后再等一会儿（秒），让它最后几个包从 USB 串口驱动里出来
TAIL_WAIT_S = 0.3
# 等后台接收线程退出的最长时间（秒）：它每 READ_TIMEOUT_S 检查一次退出标志，0.5 s 绰绰有余
JOIN_TIMEOUT_S = 0.5
# 每字节在线路上的位数：起始位 + 8 数据位 + 停止位
BITS_PER_BYTE = 10


class LineReader:
    """按行读命令行口；一次读到的多行不会丢：没用上的部分留在缓冲里给下一次调用。"""

    def __init__(self, ser: serial.Serial) -> None:
        """绑定串口，缓冲为空。

        Args:
            ser: 命令行串口。
        """
        self.ser = ser
        self.buf = b""

    def wait_for(self, needle: bytes, timeout_s: float) -> bytes:
        """读到出现包含 needle 的一行或超时为止；其他行丢弃。

        Args:
            needle: 要找的内容。
            timeout_s: 超时（秒）。

        Returns:
            包含 needle 的那一行（不含换行）；超时返回空字节串。
        """
        deadline = time.monotonic() + timeout_s
        while True:
            # 先在已缓冲的数据里找，找不到再从串口读；剩余部分留在 self.buf
            while b"\n" in self.buf:
                line, self.buf = self.buf.split(b"\n", 1)
                if needle in line:
                    return line.strip()
            if time.monotonic() >= deadline:
                return b""
            self.buf += self.ser.read(self.ser.in_waiting or 1)


def parse_kv(line: bytes) -> dict[str, int]:
    """把 ``uart loop done a=1 b=2 ...`` 解析成字典（只取 key=整数 的字段）。

    Args:
        line: 固件打印的结果行。

    Returns:
        字段名 → 整数值。
    """
    out: dict[str, int] = {}
    for tok in line.decode("ascii", errors="replace").split():
        if "=" in tok:
            k, v = tok.split("=", 1)
            if v.lstrip("-").isdigit():
                out[k] = int(v)
    return out


class Receiver(threading.Thread):
    """后台线程：持续读数据口，喂给 LoopRx 解析器。"""

    def __init__(self, ser: serial.Serial) -> None:
        """创建线程（还没开始读）。

        Args:
            ser: 已打开的数据串口。
        """
        super().__init__(daemon=True)
        self.ser = ser
        self.rx = LoopRx()
        self.total_bytes = 0
        self.stop = threading.Event()

    def run(self) -> None:
        """读到 stop 被置位为止；退出前把串口驱动里剩下的字节也读完、解析完，避免把还在路上的包误算成丢失。"""
        while not self.stop.is_set():
            self._consume(self.ser.read(self.ser.in_waiting or 1))
        self._consume(self.ser.read(self.ser.in_waiting))

    def _consume(self, data: bytes) -> None:
        """统计并解析一段收到的字节。

        Args:
            data: 收到的字节，可以为空。
        """
        if data:
            self.total_bytes += len(data)
            self.rx.feed(data)


def main() -> int:
    """运行一次双向测试并打印结果。

    Returns:
        0：两个方向都零丢失、零错误；1：有丢失或错误；2：串口或同步失败。
    """
    ap = argparse.ArgumentParser(description="USART2 ⇄ 电脑 双向 CRC 包压力测试（经 MIXHUB 串口 A）")
    ap.add_argument("--cli", required=True, help="核心板命令行串口（CH340），例如 COM3")
    ap.add_argument("--data", required=True, help="MIXHUB 串口 A，例如 COM5")
    ap.add_argument("--baud", type=int, default=DATA_BAUD, help="数据口波特率，默认 921600")
    ap.add_argument("--bytes", type=int, default=200, help="每包负载字节数 1..200")
    ap.add_argument("--rounds", type=int, default=5000, help="每个方向发送的包数")
    args = ap.parse_args()

    pkt_len = args.bytes + OVERHEAD
    try:
        cli = open_port(args.cli, CLI_BAUD)
        data = open_port(args.data, args.baud)
    except serial.SerialException as exc:
        print(f"[uart_loop] 打不开串口：{exc}", file=sys.stderr)
        return 2
    data.timeout = READ_TIMEOUT_S

    with cli, data:
        # 第 1 步：清空两边的旧数据，启动主控侧测试，等同步点
        data.reset_input_buffer()
        cli.reset_input_buffer()
        cli.write(LINE_ENDING + f"uart loop 2 {args.bytes} {args.rounds}".encode() + LINE_ENDING)
        lines = LineReader(cli)
        if not lines.wait_for(b"uart loop start", START_TIMEOUT_S):
            print("[uart_loop] 主控没有回 'uart loop start'（固件太旧或命令行没响应）", file=sys.stderr)
            return 2

        # 第 2 步：后台收，前台按批发
        rx = Receiver(data)
        rx.start()
        t0 = time.monotonic()
        batch = bytearray()
        for seq in range(args.rounds):
            batch += encode(seq % SEQ_MOD, os.urandom(args.bytes))
            if len(batch) >= WRITE_BATCH * pkt_len or seq == args.rounds - 1:
                data.write(batch)
                batch.clear()
        data.flush()
        t_sent = time.monotonic() - t0

        # 第 3 步：等主控的结果行（它在接收空闲 1 s 后才打印）
        expect_s = args.rounds * pkt_len * BITS_PER_BYTE / args.baud
        # 结果分两行打印：done 行（收发计数）和 errs 行（错误计数），两行都要等到
        done = lines.wait_for(b"uart loop done", expect_s * 2 + DONE_MARGIN_S)
        errs = lines.wait_for(b"uart loop errs", START_TIMEOUT_S) if done else b""
        time.sleep(TAIL_WAIT_S)
        rx.stop.set()
        rx.join(timeout=JOIN_TIMEOUT_S)

    if not done or not errs or rx.is_alive():
        print("[uart_loop] 没等到主控的结果行，或接收线程没能正常结束", file=sys.stderr)
        return 2
    mcu = parse_kv(done) | parse_kv(errs)
    pc = rx.rx.stats
    sent_pc = args.rounds * pkt_len

    # 两个方向分别计算：丢字节 = 发出 − CRC 正确收到；错误 = CRC 错 + 驱动层错误
    up_lost = sent_pc - mcu.get("rx_good", 0)
    up_err = mcu.get("crc_err", 0) + mcu.get("ore", 0) + mcu.get("fe", 0) + mcu.get("ne", 0)
    down_lost = mcu.get("tx_bytes", 0) - pc.good_bytes
    down_err = pc.crc_errors
    print(f"[uart_loop] 波特率 {args.baud}，每包 {pkt_len} B，每方向 {args.rounds} 包")
    print(f"  电脑 → 主控：发出 {sent_pc} B（{t_sent:.1f} s 写完），主控 CRC 正确 {mcu.get('rx_good', 0)} B，"
          f"丢 {up_lost} B（seq 推算丢包 {mcu.get('lost', 0)}），CRC 错 {mcu.get('crc_err', 0)}，"
          f"驱动层 ORE/FE/NE {mcu.get('ore', 0)}/{mcu.get('fe', 0)}/{mcu.get('ne', 0)}，"
          f"流缓冲区溢出 {mcu.get('dropped', 0)} B")
    print(f"  主控 → 电脑：主控发出 {mcu.get('tx_bytes', 0)} B（失败 {mcu.get('tx_fail', 0)} 包），"
          f"电脑 CRC 正确 {pc.good_bytes} B，丢 {down_lost} B（seq 推算丢包 {pc.lost_pkts}），"
          f"CRC 错 {pc.crc_errors}，丢弃字节 {pc.skipped_bytes}")
    print(f"  主控侧用时 {mcu.get('ms', 0)} ms")
    ok = up_lost == 0 and up_err == 0 and down_lost == 0 and down_err == 0 and mcu.get("tx_fail", 0) == 0
    print("[uart_loop] " + ("通过：两个方向零丢失、零错误" if ok else "未通过"))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
