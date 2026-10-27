"""nRF 链路台架实验：摸清 PC 端 USB nRF 收发器没有公开的空中参数（T7，Docs/protocols/nrf-link.md §2）。

做法（只用到主控命令行的 ``nrf cfg / listen / send / scan``，见 Code/Firmware/app/nrf_cmd.h）：

- ``rx``：收发器（PC 端）发包、GT-24 当接收方。GT-24 逐个尝试「自动应答 × 动态包长 × 包长 × 地址字节序」的组合，
  每个组合监听期间 PC 往收发器写一段测试串，看 GT-24 是否收到（RX_DR）。收到的那个组合就是收发器的参数。
- ``tx``：反向验证。GT-24 按候选组合发包，看 PC 端串口是否吐出数据；开自动应答发送时，
  TX_DS（result=ok）说明收发器回了 ACK，MAX_RT 说明没回。
- ``scan``：RPD 信道扫描，打印每个信道的命中次数（只收不发）。

**安全要点**：两个串口都先把 DTR/RTS 设为无效再打开（serial_term.open_port，AGENTS.md 安全红线）。
收发器的 AT 配置本脚本不改；频道要事先用 AT 指令设好，并通过 ``--ch`` 告诉脚本。

用法（在 Code/Tools 下，先激活 .venv）::

    python nrf_probe.py --cli COM3 --radio COM6 --ch 76 rx
    python nrf_probe.py --cli COM3 --radio COM6 --ch 76 tx
    python nrf_probe.py --cli COM3 scan --sweeps 200
"""

from __future__ import annotations

import argparse
import itertools
import time

import serial

from serial_term import open_port
from uart_loop import LineReader

# 主控命令行和收发器的波特率（固件 USART1；收发器 AT? 回读 115200）
CLI_BAUD = 115200
RADIO_BAUD = 115200
# 收发器 AT? 回读的地址（2026-10-27），按它显示的顺序
RADIO_ADDR = bytes([0x11, 0x22, 0x33, 0x44, 0x55])
# 每个组合监听多久（ms）以及期间 PC 发几次测试串
LISTEN_MS = 1200
PC_SENDS = 4
# PC 发的测试串：可打印字符，长度 5，方便在负载里认出来
TEST_TEXT = b"HELLO"
# 命令执行结果的等待时间（秒）
CMD_TIMEOUT_S = 3.0


def cli_cmd(rd: LineReader, ser: serial.Serial, cmd: str, needle: bytes,
            timeout_s: float = CMD_TIMEOUT_S) -> bytes:
    """发一条命令行命令，等包含 needle 的那一行。

    Args:
        rd: 命令行口的行读取器。
        ser: 命令行串口。
        cmd: 命令文本（不含换行）。
        needle: 结果行里一定会出现的内容。
        timeout_s: 超时（秒）。

    Returns:
        结果行；超时返回空字节串。
    """
    ser.write(cmd.encode("ascii") + b"\r\n")
    return rd.wait_for(needle, timeout_s)


def addr_hex(order: str) -> str:
    """按字节序给出 ``nrf cfg`` 的地址参数。

    Args:
        order: ``"as-shown"`` = 收发器显示顺序作为寄存器写入顺序（第一个字节是最低字节）；``"reversed"`` = 反过来。

    Returns:
        10 位十六进制字符串。
    """
    b = RADIO_ADDR if order == "as-shown" else RADIO_ADDR[::-1]
    return b.hex()


def combos() -> list[tuple[str, str, int]]:
    """列出要尝试的 (地址字节序, flags, 包长) 组合。

    flags：``-`` 不开自动应答、``a`` 自动应答、``ad`` 自动应答 + 动态包长。静态包长先试 32
    （商家说明「第 0 字节是长度」暗示定长包），再试 TEST_TEXT 本身长度和加长度字节后的长度。

    Returns:
        组合列表。
    """
    out: list[tuple[str, str, int]] = []
    for order, flags in itertools.product(("as-shown", "reversed"), ("-", "a", "ad")):
        plens = (32,) if "d" in flags else (32, len(TEST_TEXT), len(TEST_TEXT) + 1)
        out += [(order, flags, p) for p in plens]
    return out


def probe_rx(cli: serial.Serial, radio: serial.Serial, ch: int, rate: str) -> None:
    """收发器发、GT-24 收：逐个组合监听，打印每个组合收到的包。

    Args:
        cli: 主控命令行串口。
        radio: 收发器串口。
        ch: 频道。
        rate: 空中速率参数（``2m`` 等）。
    """
    rd = LineReader(cli)
    for order, flags, plen in combos():
        line = cli_cmd(rd, cli, f"nrf cfg {ch} {rate} 2 {flags} {plen} {addr_hex(order)}", b"nrf cfg")
        if b"ok" not in line:
            print(f"[{order} {flags} plen={plen}] cfg failed: {line!r}")
            continue
        cli.write(f"nrf listen {LISTEN_MS}\r\n".encode("ascii"))
        # 监听期间均匀地发几次测试串
        time.sleep(0.15)
        for _ in range(PC_SENDS):
            radio.write(TEST_TEXT)
            time.sleep(LISTEN_MS / 1000 / (PC_SENDS + 1))
        # 收集 rx 行直到 done
        pkts: list[str] = []
        deadline = time.monotonic() + LISTEN_MS / 1000 + CMD_TIMEOUT_S
        while time.monotonic() < deadline:
            ln = rd.wait_for(b"", deadline - time.monotonic())
            if ln.startswith(b"rx "):
                pkts.append(ln.decode(errors="replace"))
            if b"listen done" in ln:
                break
        radio.reset_input_buffer()
        print(f"[{order:8} {flags:2} plen={plen:2}] pkts={len(pkts)}")
        for p in pkts[:3]:
            print("    " + p)


def probe_tx(cli: serial.Serial, radio: serial.Serial, ch: int, rate: str, plen: int,
             order: str) -> None:
    """GT-24 发、收发器收：分别用「不开 / 开自动应答」各发几包，看 PC 收到什么、TX 结果是什么。

    Args:
        cli: 主控命令行串口。
        radio: 收发器串口。
        ch: 频道。
        rate: 空中速率参数。
        plen: 静态包长。
        order: 地址字节序（见 addr_hex）。
    """
    rd = LineReader(cli)
    for flags in ("-", "a"):
        line = cli_cmd(rd, cli, f"nrf cfg {ch} {rate} 2 {flags} {plen} {addr_hex(order)}", b"nrf cfg")
        print(f"[tx {flags}] {line.decode(errors='replace')}")
        radio.reset_input_buffer()
        # 负载：第 0 字节 = 后面有效数据的长度（商家说明），后面是 "PING<n>"，其余补 0
        for n in range(3):
            body = f"PING{n}".encode("ascii")
            payload = bytes([len(body)]) + body
            payload += bytes(plen - len(payload))
            res = cli_cmd(rd, cli, f"nrf send {payload.hex()}", b"nrf send")
            time.sleep(0.2)
            got = radio.read(radio.in_waiting or 1)
            print(f"    send {payload[:8].hex()}... -> {res.decode(errors='replace')}; PC got {got!r}")


def probe_scan(cli: serial.Serial, sweeps: int) -> None:
    """RPD 扫描并打印结果行。

    Args:
        cli: 主控命令行串口。
        sweeps: 每个信道采样次数。
    """
    rd = LineReader(cli)
    cli.write(f"nrf scan {sweeps}\r\n".encode("ascii"))
    deadline = time.monotonic() + sweeps * 0.05 + CMD_TIMEOUT_S
    while time.monotonic() < deadline:
        ln = rd.wait_for(b"", deadline - time.monotonic())
        if ln.startswith(b"scan ") or ln.startswith(b"nrf scan"):
            print(ln.decode())
        if ln.startswith(b"scan ch=112"):
            break


def main() -> None:
    """解析参数并执行所选实验。"""
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--cli", required=True, help="主控命令行串口（核心板 CH340）")
    ap.add_argument("--radio", help="USB nRF 收发器串口（rx / tx 需要）")
    ap.add_argument("--ch", type=int, default=76, help="频道（收发器 AT+FREQ 对应的 RF_CH）")
    ap.add_argument("--rate", default="2m", choices=("250k", "1m", "2m"), help="空中速率")
    ap.add_argument("--plen", type=int, default=32, help="tx 实验的静态包长")
    ap.add_argument("--order", default="as-shown", choices=("as-shown", "reversed"), help="tx 实验的地址字节序")
    ap.add_argument("--sweeps", type=int, default=200, help="scan 每个信道的采样次数")
    ap.add_argument("what", choices=("rx", "tx", "scan"))
    args = ap.parse_args()

    cli = open_port(args.cli, CLI_BAUD)
    radio = open_port(args.radio, RADIO_BAUD) if args.radio else None
    try:
        if args.what == "scan":
            probe_scan(cli, args.sweeps)
        elif radio is None:
            ap.error("rx / tx 需要 --radio")
        elif args.what == "rx":
            probe_rx(cli, radio, args.ch, args.rate)
        else:
            probe_tx(cli, radio, args.ch, args.rate, args.plen, args.order)
    finally:
        cli.close()
        if radio is not None:
            radio.close()


if __name__ == "__main__":
    main()
