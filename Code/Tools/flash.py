"""一条命令完成：编译 → 让主控进入系统 Bootloader → 经 COM 口烧录 → Go 启动应用 → 读启动日志。

不需要 ST-Link，也不用手动接 BOOT0。进入 Bootloader 有两条路（用户 2026-10-25 选定「b 为主、a 备用」）：

1. **主路（方案 b）**：给正在运行的固件发命令行命令 ``reboot boot``，固件在 .noinit RAM 写标志后软件复位，
   ``main()`` 第一句检查到标志就跳到系统存储器 Bootloader（Code/Firmware/bsp/sysboot.h）。
   不依赖 CH340 的 DTR/RTS，换电脑、换驱动都稳。
2. **备用（方案 a）**：固件没响应（第一次烧、程序崩了、旧固件没有 reboot 命令）时，用 DTR/RTS 时序
   通过核心板的一键下载电路（Q3、Q4）复位并拉高 BOOT0。时序是 **2026-10-25 在本机实测**得到的，
   **与原理图推导的极性相反**（详见 Code/Firmware/README.md §7），换驱动可能失效，所以只作备用。

两条路都以 STM32_Programmer_CLI 能连上 Bootloader 为准；烧录后用 Bootloader 的 Go 命令（``-g``）启动应用，
应用发现自己是被 Go 启动的会再软件复位一次，从干净的复位态开始运行。

**安全要点**：本脚本每次打开串口都先把 DTR、RTS 设为无效（AGENTS.md 安全红线）。实测这个状态下
不会复位、也不会拉高 BOOT0。整车上电时不要用本脚本（USB 线会给 5V 倒灌，见 power.md §5）。

用法（在仓库根目录，先激活 Code/Tools/.venv）::

    python Code/Tools/flash.py                 # 自动找 CH340 串口，编译 Debug 并烧录
    python Code/Tools/flash.py --port COM3     # 指定串口
    python Code/Tools/flash.py --no-build      # 不编译，直接烧现有的 hex
    python Code/Tools/flash.py --method dtr-rts   # 强制走备用路线（调试用）
"""

from __future__ import annotations

import argparse
import os
import re
import shutil
import subprocess
import sys
import time
from pathlib import Path
from typing import Callable

import serial
from serial.tools import list_ports

from serial_term import DEFAULT_BAUD, LINE_ENDING, open_port

# 仓库内路径：本文件在 Code/Tools/，固件工程在 Code/Firmware/
TOOLS_DIR = Path(__file__).resolve().parent
FIRMWARE_DIR = TOOLS_DIR.parent / "Firmware"
# flash.py 专用的构建目录：与 VS Code 用的 build/Debug 分开，避免两边 CMake 缓存（cube-cmake 与 cmake）互相干扰
DEFAULT_BUILD_DIR = FIRMWARE_DIR / "build" / "flash-Debug"

# 应用的启动地址：主 Flash 起始（参考手册中文版 §2.4 存储器映射）
APP_START_ADDR = "0x08000000"

# 固件 reboot boot 的回显里一定包含这个词（Code/Firmware/app/cli_task.c cmd_reboot，改文字要同步改这里）
REBOOT_ACK = b"bootloader"
# 等固件回显的最长时间（秒）：命令行任务空闲时几 ms 内就会回复，留 1 s 余量给正在打印的大段输出
REBOOT_REPLY_TIMEOUT_S = 1.0
# 固件打印完提示后等 50 ms 才复位（CLI_REBOOT_DRAIN_MS），复位 + 跳转 Bootloader 不到 1 ms；
# 这里等 0.3 s 再把串口交给 STM32_Programmer_CLI，保证 Bootloader 已经在等同步字节
BOOT_SETTLE_S = 0.3

# 备用路线的 DTR/RTS 时序（pyserial 的布尔值，True = 有效）。2026-10-25 本机实测：
#   rts=True、dtr=False 时复位；复位释放那一刻 dtr=True 则 BOOT0 为高（进 Bootloader）。
# 所以：先 rts=True（复位）→ dtr=True（释放复位，BOOT0 高）→ rts=False → dtr=False（回到空闲，不再复位）。
# 每一步保持 0.1 s：远大于 NRST 上 100 nF 电容的充放电时间（原理图 C14），保证复位脉冲完整。
# 每个元组是 (dtr, rts)
DTR_RTS_BOOT_SEQ: list[tuple[bool, bool]] = [(False, True), (True, True), (True, False), (False, False)]
DTR_RTS_STEP_S = 0.1

# STM32_Programmer_CLI 的串口参数：Bootloader 要求 8 位数据、偶校验、1 停止位（CLI 默认就是）；
# 115200 是本机实测能稳定烧录的波特率（README §7 曾在 57600 下也成功）
PROG_BAUD = 115200

# STM32_Programmer_CLI 打开串口时的 RTS/DTR 状态。参数名与取值出自 STM32_Programmer_CLI --help
# （v2.23.0「UART port optional parameters」：「rts=<status> : low or high」「dtr=<status> : low or high」）。
# 不显式给出时 CLI 用它自己的默认值，换版本可能变化；这里固定为 low/low。
# 2026-10-26 本机实测（先 reboot boot 进 Bootloader，再用 CLI 连接 + Go，五种组合各一次）：
#   不传 / low,low / high,high / rts=low,dtr=high：连接成功；rts=high,dtr=low：连接失败（板子被复位）。
# 即 CLI 的 high 对应 pyserial 的 True（信号有效）；low/low 等同上面的空闲状态 (dtr, rts) = (False, False)，
# 不复位、BOOT0 低。注意这里的 low/high 是 CLI 的逻辑取值，与引脚电平的对应关系同上，仍「待核实」
PROG_RTS = "low"
PROG_DTR = "low"

# 启动后读日志的时间（秒）：启动信息 + 150 ms 等待 + 自检约 15 ms，不到 0.5 s 就打印完；
# 取 2.5 s，留出 Go 之后应用自复位一次、以及 Windows 重新打开串口的时间
BOOT_LOG_S = 2.5

# 固件启动横幅的开头（Code/Firmware/app/cli_task.c cli_task 第 2 步："=== gongchuang-rescue firmware ..."），
# 读到它才算应用已经跑起来；改横幅文字要同步改这里
BOOT_BANNER = b"=== gongchuang-rescue"


def version_key(name: str) -> tuple[int, ...]:
    """把 STM32Cube 工具包的版本目录名转成可比较的元组，用来挑最新版本。

    Args:
        name: 目录名，例如 ``"14.3.1+st.2"``、``"4.4.0+st.1"``、``"2.23.0"``。

    Returns:
        各段数字组成的元组，例如 ``(14, 3, 1, 2)``；不含数字时返回空元组（排在最前）。
    """
    return tuple(int(x) for x in re.findall(r"\d+", name))


def find_bundle_bin(bundle: str) -> Path | None:
    """在 STM32Cube for VS Code 的工具包目录里找某个工具的最新版本的 bin 目录。

    Args:
        bundle: 工具包名，例如 ``"cmake"``、``"ninja"``、``"gnu-tools-for-stm32"``、``"programmer"``。

    Returns:
        ``%LOCALAPPDATA%/stm32cube/bundles/<bundle>/<最新版本>/bin``；不存在时返回 None。
    """
    root = Path(os.environ.get("LOCALAPPDATA", "")) / "stm32cube" / "bundles" / bundle
    if not root.is_dir():
        return None
    versions = sorted((d for d in root.iterdir() if d.is_dir()), key=lambda d: version_key(d.name))
    for d in reversed(versions):
        if (d / "bin").is_dir():
            return d / "bin"
    return None


def find_programmer() -> Path:
    """找 STM32_Programmer_CLI.exe：环境变量 → PATH → VS Code 工具包 → 常见安装目录。

    Returns:
        可执行文件路径。

    Raises:
        FileNotFoundError: 都找不到。
    """
    env = os.environ.get("STM32_PROGRAMMER_CLI")
    if env and Path(env).is_file():
        return Path(env)
    on_path = shutil.which("STM32_Programmer_CLI")
    if on_path:
        return Path(on_path)
    # 先找 VS Code 扩展自带的，再找 STM32CubeProgrammer 的默认安装目录；装在别处的用环境变量指定
    candidates: list[Path] = []
    bundle = find_bundle_bin("programmer")
    if bundle:
        candidates.append(bundle / "STM32_Programmer_CLI.exe")
    candidates.append(
        Path(r"C:\Program Files\STMicroelectronics\STM32Cube\STM32CubeProgrammer\bin\STM32_Programmer_CLI.exe"))
    for c in candidates:
        if c.is_file():
            return c
    raise FileNotFoundError("找不到 STM32_Programmer_CLI.exe，请设置环境变量 STM32_PROGRAMMER_CLI")


def build(build_dir: Path) -> Path:
    """用 VS Code 扩展自带的 CMake、Ninja、arm-none-eabi-gcc 交叉编译固件（Debug）。

    Args:
        build_dir: 构建目录（第一次会自动 configure）。

    Returns:
        生成的 Firmware.hex 路径。

    Raises:
        RuntimeError: 找不到工具或编译失败。
    """
    bins = {b: find_bundle_bin(b) for b in ("cmake", "ninja", "gnu-tools-for-stm32")}
    missing = [b for b, p in bins.items() if p is None]
    if missing:
        raise RuntimeError(f"找不到 STM32Cube 工具包：{missing}（先在 VS Code 里打开一次固件工程让扩展下载）")
    env = dict(os.environ)
    # 把工具包放到 PATH 最前面：CMake 据此找到 ninja 和 arm-none-eabi-gcc，而不是系统里别的版本
    env["PATH"] = os.pathsep.join(str(p) for p in bins.values()) + os.pathsep + env.get("PATH", "")
    # cmake 本身要写全路径：Windows 上 subprocess 按父进程的 PATH 查找可执行文件，不看传入的 env
    cmake = str(bins["cmake"] / "cmake.exe")

    # 第一次：configure（Ninja + 工程自带的工具链文件）；之后 cmake --build 会自动处理增量
    if not (build_dir / "build.ninja").is_file():
        subprocess.run(
            [cmake, "-S", str(FIRMWARE_DIR), "-B", str(build_dir), "-G", "Ninja",
             f"-DCMAKE_TOOLCHAIN_FILE={FIRMWARE_DIR / 'cmake' / 'gcc-arm-none-eabi.cmake'}",
             "-DCMAKE_BUILD_TYPE=Debug"],
            check=True, env=env)
    result = subprocess.run([cmake, "--build", str(build_dir)], env=env)
    if result.returncode != 0:
        raise RuntimeError("编译失败")
    hex_path = build_dir / "Firmware.hex"
    if not hex_path.is_file():
        raise RuntimeError(f"编译成功但没找到 {hex_path}")
    return hex_path


def detect_port() -> str:
    """自动找核心板的 CH340 串口。

    Returns:
        串口名，例如 ``"COM3"``。

    Raises:
        RuntimeError: 没找到，或者找到不止一个（此时要求用户用 --port 指定）。
    """
    ports = [p.device for p in list_ports.comports() if "CH340" in (p.description or "")]
    if len(ports) == 1:
        return ports[0]
    if not ports:
        raise RuntimeError("没找到 CH340 串口：检查 USB 线是否插在核心板 COM 口（J9）")
    raise RuntimeError(f"找到多个 CH340 串口 {ports}，请用 --port 指定")


def enter_bootloader_by_cli(port: str) -> bool:
    """主路：给运行中的固件发 ``reboot boot``，看到确认回显即认为它已去复位进 Bootloader。

    Args:
        port: 串口名。

    Returns:
        收到确认回显返回 True；固件没响应、或是旧固件不认识这条命令时返回 False。
    """
    with open_port(port, DEFAULT_BAUD) as ser:
        ser.reset_input_buffer()
        # 先发一个空行：如果命令行里残留了半行输入，先把它结束掉，避免和 reboot 拼成一行
        ser.write(LINE_ENDING + b"reboot boot" + LINE_ENDING)
        deadline = time.monotonic() + REBOOT_REPLY_TIMEOUT_S
        reply = b""
        while time.monotonic() < deadline:
            reply += ser.read(ser.in_waiting or 1)
            if REBOOT_ACK in reply:
                break
    if REBOOT_ACK not in reply:
        return False
    time.sleep(BOOT_SETTLE_S)
    return True


def enter_bootloader_by_dtr_rts(port: str) -> None:
    """备用路线：按实测时序拨动 DTR/RTS，经一键下载电路复位并拉高 BOOT0。

    Args:
        port: 串口名。
    """
    with open_port(port, DEFAULT_BAUD) as ser:
        for dtr, rts in DTR_RTS_BOOT_SEQ:
            ser.dtr = dtr
            ser.rts = rts
            time.sleep(DTR_RTS_STEP_S)
    time.sleep(BOOT_SETTLE_S)


def program(cli: Path, port: str, hex_path: Path) -> bool:
    """调用 STM32_Programmer_CLI：连接 Bootloader → 写入并校验 → Go 到应用起始地址。

    Args:
        cli: STM32_Programmer_CLI.exe 路径。
        port: 串口名。
        hex_path: 要烧录的 hex 文件。

    Returns:
        CLI 退出码为 0 返回 True。
    """
    cmd = [str(cli), "-c", f"port={port}", f"br={PROG_BAUD}", f"rts={PROG_RTS}", f"dtr={PROG_DTR}",
           "-w", str(hex_path), "-v", "-g", APP_START_ADDR]
    print("[flash] " + " ".join(cmd), flush=True)
    return subprocess.run(cmd).returncode == 0


def read_boot_log(port: str, seconds: float) -> bytes:
    """打开串口（DTR/RTS 无效）读启动日志。

    Args:
        port: 串口名。
        seconds: 读多久，单位 s。

    Returns:
        收到的全部字节。
    """
    data = b""
    with open_port(port, DEFAULT_BAUD) as ser:
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            data += ser.read(ser.in_waiting or 1)
    return data


def enter_and_program(method: str, try_cli: Callable[[], bool], do_dtr_rts: Callable[[], None],
                      do_program: Callable[[], bool]) -> str | None:
    """按选定方式进入 Bootloader 并烧录；auto 模式下主路任何一步失败都再走一次备用路线。

    依赖以函数形式传入（真实串口操作或测试里的假实现），本函数只负责决定走哪条路、什么时候换路。

    Args:
        method: ``"auto"``（先 reboot boot，失败再 DTR/RTS）、``"cli"``（只用 reboot boot）、
            ``"dtr-rts"``（只用 DTR/RTS）。
        try_cli: 发 reboot boot，收到固件确认返回 True。
        do_dtr_rts: 拨动 DTR/RTS 进 Bootloader（无法确认结果，以随后烧录能否连上为准）。
        do_program: 连接 Bootloader 并烧录、校验、Go，成功返回 True。

    Returns:
        成功时返回所用路线的名称（``"reboot boot"`` 或 ``"DTR/RTS"``）；全部失败返回 None。
    """
    # 主路：固件确认收到命令、而且随后真能连上 Bootloader 烧录成功，才算这条路走通
    if method in ("auto", "cli"):
        if try_cli():
            if do_program():
                return "reboot boot"
            print("[flash] 发了 reboot boot，但烧录没成功", flush=True)
        else:
            print("[flash] 固件没有响应 reboot boot（第一次烧、程序崩溃或旧固件没有这条命令）", flush=True)
        if method == "cli":
            return None
        print("[flash] 改用 DTR/RTS 时序（备用路线）", flush=True)

    # 备用路线（auto 的第二次尝试，或 --method dtr-rts 直接走这里）
    do_dtr_rts()
    if do_program():
        return "DTR/RTS"
    return None


def main() -> int:
    """解析参数并执行完整流程。

    Returns:
        进程退出码：0 成功；1 编译或找工具失败；2 进不了 Bootloader 或烧录失败；3 烧录成功但没看到启动日志。
    """
    parser = argparse.ArgumentParser(description="编译并经 COM 口烧录 STM32 固件（免接 BOOT0）")
    parser.add_argument("--port", help="串口名，例如 COM3；省略时自动找 CH340")
    parser.add_argument("--no-build", action="store_true", help="不编译，直接烧构建目录里现有的 hex")
    parser.add_argument("--build-dir", type=Path, default=DEFAULT_BUILD_DIR, help="构建目录")
    parser.add_argument("--method", choices=["auto", "cli", "dtr-rts"], default="auto",
                        help="进 Bootloader 的方式：auto = 先 reboot boot，失败再 DTR/RTS")
    args = parser.parse_args()

    # 第 1 步：编译（或直接用现有 hex）
    try:
        hex_path = args.build_dir / "Firmware.hex" if args.no_build else build(args.build_dir)
        if not hex_path.is_file():
            raise RuntimeError(f"没有 {hex_path}，去掉 --no-build 先编译")
        cli = find_programmer()
        port = args.port or detect_port()
    except (RuntimeError, FileNotFoundError, subprocess.CalledProcessError) as exc:
        print(f"[flash] {exc}", file=sys.stderr)
        return 1
    print(f"[flash] hex = {hex_path}\n[flash] port = {port}", flush=True)

    # 第 2、3 步：进 Bootloader 并烧录（含主路失败后的备用路线）
    try:
        via = enter_and_program(
            args.method,
            try_cli=lambda: enter_bootloader_by_cli(port),
            do_dtr_rts=lambda: enter_bootloader_by_dtr_rts(port),
            do_program=lambda: program(cli, port, hex_path))
    except serial.SerialException as exc:
        print(f"[flash] 打不开 {port}：{exc}\n"
              "        串口可能被 serial_term.py、串口助手或 STM32CubeProgrammer 占用，关掉后重试", file=sys.stderr)
        return 2
    if via is None:
        print("[flash] 没能进入 Bootloader 并烧录成功；按 README §7.2 手动接 BOOT0", file=sys.stderr)
        return 2
    print(f"[flash] 经 {via} 进入 Bootloader，烧录校验成功并已 Go", flush=True)

    # 第 4 步：读启动日志，看到启动横幅才算成功
    log = read_boot_log(port, BOOT_LOG_S)
    print(log.decode("utf-8", errors="replace"), flush=True)
    if BOOT_BANNER not in log:
        print("[flash] 没看到启动信息：按一下复位键，或用 serial_term.py 查看", file=sys.stderr)
        return 3
    print("[flash] 完成", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
