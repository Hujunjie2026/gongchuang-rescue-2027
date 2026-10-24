"""简易串口终端：实时打印主控（USART1 → CH340 → COM 口）的输出，并可以发送一行命令。

用途：查看固件启动日志和自检结果，手动敲命令行命令（help、ver、uptime、selftest、led）。

**安全要点**：核心板 CH340 的 DTR/RTS 接了一键下载电路，会拉 RST 和 BOOT0
（Docs/datasheets/INDEX.md「一键下载电路」，AGENTS.md 安全红线）。本脚本在 ``open()`` 之前
把 DTR、RTS 设为无效，打开串口不会让板子复位或进入 Bootloader。

用法（先激活 Code/Tools/.venv，见 Code/Tools/README.md）::

    python serial_term.py                       # 列出可用串口
    python serial_term.py COM5                  # 交互模式：输入一行回车即发送，Ctrl+C 退出
    python serial_term.py COM5 --send selftest  # 打开后先发一条命令
    python serial_term.py COM5 --seconds 15     # 只接收 15 秒后自动退出（便于脚本或 AI 抓日志）

固件按整行接收命令、不回显，本脚本会在本地显示发出的命令（前缀 ``>>``）。
"""

from __future__ import annotations

import argparse
import sys
import threading
import time

import serial
from serial.tools import list_ports

# 固件 USART1 的波特率，115200 8N1（Code/Firmware/README.md §1.2）
DEFAULT_BAUD = 115200

# 读串口的超时（秒）：读线程每 0.1 s 检查一次是否该退出，同时不让 CPU 空转
READ_TIMEOUT_S = 0.1

# 固件命令行把 \r 和 \n 都当作行结束（protocol/line_asm.h），发 \r\n 兼容所有串口工具的习惯
LINE_ENDING = b"\r\n"

# --send 多条命令之间的间隔（秒）：最慢的 selftest 约 15 ms 跑完、输出约 600 字节，
# 115200 bps 下约 55 ms 发完；留 0.3 s，让上一条的输出完整打印后再发下一条，屏幕上不交错
SEND_GAP_S = 0.3


def list_serial_ports() -> None:
    """打印本机所有串口及其描述，方便找到 CH340 对应的 COM 号。"""
    ports = list(list_ports.comports())
    if not ports:
        print("没有找到串口。请检查 USB 线是否插在核心板的 COM 口（J9）上、CH340 驱动是否已安装。")
        return
    for p in ports:
        print(f"{p.device:8s} {p.description}")


def open_port(port: str, baud: int) -> serial.Serial:
    """打开串口，并保证打开过程中 DTR/RTS 始终无效。

    Args:
        port: 串口名，例如 ``"COM5"``。
        baud: 波特率，单位 bit/s。

    Returns:
        已打开的串口对象。

    Raises:
        serial.SerialException: 串口不存在或被别的程序（例如 STM32CubeProgrammer）占用。
    """
    ser = serial.Serial()
    ser.port = port
    ser.baudrate = baud
    ser.timeout = READ_TIMEOUT_S
    # 必须在 open() 之前设置：pyserial 会在打开时直接按这两个值配置线路，DTR/RTS 一次也不会被拉有效
    ser.dtr = False
    ser.rts = False
    ser.open()
    return ser


def reader_loop(ser: serial.Serial, stop: threading.Event) -> None:
    """后台线程：把收到的字节实时写到标准输出，直到 ``stop`` 被置位。

    Args:
        ser: 已打开的串口。
        stop: 退出标志，主线程置位后本函数在 READ_TIMEOUT_S 内返回。
    """
    out = sys.stdout
    while not stop.is_set():
        try:
            # 有多少读多少（至少等 1 字节或超时），保证输出的实时性
            data = ser.read(ser.in_waiting or 1)
        except serial.SerialException as exc:
            print(f"\n[serial_term] 串口读取出错：{exc}", file=sys.stderr)
            stop.set()
            return
        if data:
            # 固件只输出 ASCII；万一出现乱码字节（例如波特率不对），用替换字符显示而不是抛异常
            out.write(data.decode("utf-8", errors="replace"))
            out.flush()


def send_line(ser: serial.Serial, line: str) -> None:
    """发送一行命令（自动补行结束符），并在本地显示发出的内容。

    Args:
        ser: 已打开的串口。
        line: 命令文本，不含换行符，例如 ``"led 0 on"``。
    """
    ser.write(line.encode("ascii", errors="replace") + LINE_ENDING)
    ser.flush()
    print(f">> {line}", flush=True)


def main() -> int:
    """解析命令行参数并运行终端。

    Returns:
        进程退出码：0 正常，1 串口打开失败。
    """
    parser = argparse.ArgumentParser(description="简易串口终端（打开时不触发主控复位）")
    parser.add_argument("port", nargs="?", help="串口名，例如 COM5；省略则列出可用串口")
    parser.add_argument("--baud", type=int, default=DEFAULT_BAUD, help="波特率，默认 115200")
    parser.add_argument("--send", action="append", default=[], help="打开后先发送的命令，可重复多次")
    parser.add_argument(
        "--seconds", type=float, default=None, help="只接收这么多秒后退出（不读键盘输入）"
    )
    args = parser.parse_args()

    # 没给串口名：只列出串口，帮用户找 COM 号
    if args.port is None:
        list_serial_ports()
        return 0

    try:
        ser = open_port(args.port, args.baud)
    except serial.SerialException as exc:
        print(f"[serial_term] 打不开 {args.port}：{exc}", file=sys.stderr)
        print("如果 STM32CubeProgrammer 正连着这个口，请先点 Disconnect 或关掉它。", file=sys.stderr)
        return 1

    print(f"[serial_term] 已打开 {args.port} @ {args.baud}（DTR/RTS 无效），Ctrl+C 退出", flush=True)
    stop = threading.Event()
    reader = threading.Thread(target=reader_loop, args=(ser, stop), daemon=True)
    reader.start()

    try:
        # 先发命令行参数里指定的命令；每条之间停一下，让上一条的输出先打印完
        for cmd in args.send:
            send_line(ser, cmd)
            time.sleep(SEND_GAP_S)

        if args.seconds is not None:
            # 定时模式：只接收，不读键盘
            stop.wait(args.seconds)
        else:
            # 交互模式：每输入一行就发送一行；stdin 结束（Ctrl+Z 回车 / Ctrl+D）时退出
            for line in sys.stdin:
                if stop.is_set():
                    break
                send_line(ser, line.rstrip("\r\n"))
    except KeyboardInterrupt:
        pass
    finally:
        # 先让读线程退出再关串口，避免它在已关闭的串口上读取报错
        stop.set()
        reader.join(timeout=1.0)
        ser.close()
        print("\n[serial_term] 已关闭串口", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
