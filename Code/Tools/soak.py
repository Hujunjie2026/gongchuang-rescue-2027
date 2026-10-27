"""全系统浸泡测试（T15）：MaixCAM2 链路满频率收发 + nRF 遥测 + I²C 传感器采样 + 命令行每秒查询，连续运行并汇总。

同时用三个串口：
- ``--data``（MIXHUB 串口 A，921600）：复用 maix_sim.Sim 扮演 MaixCAM2，按协议频率发 STATUS / TARGETS / OPPONENT /
  LANDMARKS / CLAW_CHECK，即时应答 TIME_SYNC_REQ；
- ``--radio``（USB nRF 收发器）：复用 nrf_term.Link 只收遥测（不发任何东西），按帧序号统计车→PC 丢帧；
- ``--cli``（核心板 CH340）：每秒轮流发一条只读查询（imu / tof / vlink / nrf / i2c / bat / uptime），
  每 ``TOP_EVERY_S`` 秒发一次 ``top``，全部输出带时间戳写进日志。

结束时打印：各任务 CPU 占用和栈余量最小值、堆最小余量、复位原因与看门狗复位次数、
I²C / UART / nRF / maix 各类错误计数、各链路实际速率。判定规则见 Docs/tests/measurement-guide.md T15。

加速模式 ``--accel K``（例如 6 倍 × 5 分钟 ≈ 正常 30 分钟的事件数）：
- 电脑发起的流量乘 K：MaixCAM2 上行各消息周期 ÷ K，命令行查询周期 ÷ K（最快 0.2 s）；
- 同时经 nRF 以 ``--cmd-hz`` 发带序号命令（CMD_DRIVE(0, 0) 与 PARAM_GET 交替，不接执行器），统计最终失败数；
- 每 30 s 查一次 top，检查堆余量是否随时间下降（泄漏要看趋势，不靠时长）。
车自己定节奏的路径（BMI323 100 Hz、遥测 20 Hz、MaixCAM2 下行）加速不了，5 分钟只有 30 分钟的 1/6 样本；
随时间累积的问题（发热、慢泄漏、71 分钟的定时器回绕）也压缩不了，所以 30 分钟正常模式保留作里程碑测试。

**安全要点**：三个串口都先把 DTR/RTS 设为无效再打开（serial_term.open_port，AGENTS.md 安全红线）。
本脚本不发任何会让执行器动作的命令（命令行只发只读查询，nRF 只收不发）。

用法（在 Code/Tools 下，先激活 .venv）::

    python soak.py --cli COM3 --data COM5 --radio COM6 --minutes 30 --log soak.log
"""

from __future__ import annotations

import argparse
import re
import sys
import threading
import time
from pathlib import Path

import maix_sim
import nrf_msg as nm
from nrf_term import Link
from serial_term import LINE_ENDING, open_port

# 命令行轮询的命令（每秒一条，轮流发）；都是只读命令，比赛模式下也放行
QUERIES = ["imu", "tof", "vlink", "nrf", "i2c", "bat", "uptime"]
# 每隔多少秒打印一次进度
REPORT_EVERY_S = 300.0
# 每隔多少秒查一次 top（top 本身阻塞 TOP_WINDOW_MS）；加速模式 30 s 一次，堆趋势要有足够的点
TOP_EVERY_S = 60.0
TOP_EVERY_ACCEL_S = 30.0
# 加速模式下命令行查询周期的下限（秒）：命令行回复约 0.1 s，再快会互相挤
QUERY_PERIOD_MIN_S = 0.2
TOP_WINDOW_MS = 1000
# 命令行回复的结束标志（提示符）和等待上限（秒）
PROMPT = b"\n>"
CLI_TIMEOUT_S = 3.0
# 命令行查询周期（秒）
QUERY_PERIOD_S = 1.0
# 等 maix 接收线程退出的上限（秒）
JOIN_TIMEOUT_S = 1.0
# key=value 中的整数值
KV = re.compile(r"(\w+)=(-?\d+)")


class CliPort:
    """命令行口：发一条命令，读到提示符为止，返回整段回复。"""

    def __init__(self, port: str, log_path: Path) -> None:
        """打开串口（DTR/RTS 无效）和日志文件。

        Args:
            port: 串口名。
            log_path: 日志文件路径（追加写，UTF-8）。
        """
        self.ser = open_port(port, maix_sim.CLI_BAUD)
        self.log = log_path.open("a", encoding="utf-8")
        self.t0 = time.monotonic()

    def query(self, cmd: str, timeout_s: float = CLI_TIMEOUT_S) -> str:
        """发命令并收集回复，带时间戳写日志。

        Args:
            cmd: 命令。
            timeout_s: 等提示符的上限（秒）。

        Returns:
            回复文本（不含命令本身）。
        """
        self.ser.reset_input_buffer()
        self.ser.write(cmd.encode("ascii") + LINE_ENDING)
        buf = b""
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline and PROMPT not in buf:
            buf += self.ser.read(self.ser.in_waiting or 1)
        text = buf.decode("ascii", errors="replace")
        self.log.write(f"--- t={time.monotonic() - self.t0:8.1f}s > {cmd}\n{text.strip()}\n")
        self.log.flush()
        return text

    def close(self) -> None:
        """关闭串口和日志。"""
        self.ser.close()
        self.log.close()


def kv_lines(text: str) -> dict[str, dict[str, int]]:
    """把回复按行解析成 {行首两个词: {key: 整数}}，例如 "bus2 xfers=..." → {"bus2": {...}}。

    Args:
        text: 命令回复。

    Returns:
        行标签 → 字段字典。行标签取第一个词；第一个词后面紧跟的非 key=value 词也并进标签（如 "nrf msgs"）。
        同一标签的多行（如 "imu state=..." 和 "imu seq=..."）字段合并。
    """
    out: dict[str, dict[str, int]] = {}
    for line in text.splitlines():
        words = line.split()
        if not words or "=" in words[0]:
            continue
        tag = words[0] if len(words) < 2 or "=" in words[1] else f"{words[0]} {words[1]}"
        fields = {k: int(v) for k, v in KV.findall(line)}
        if fields:
            out.setdefault(tag, {}).update(fields)
    return out


def parse_top(text: str) -> tuple[dict[str, tuple[float, int]], dict[str, int], str]:
    """解析 top 的输出。

    Args:
        text: top 回复。

    Returns:
        (任务名 → (CPU %, 栈最少剩余字节), 汇总行字段, 复位原因)。
    """
    tasks: dict[str, tuple[float, int]] = {}
    summary: dict[str, int] = {}
    reset = "?"
    for line in text.splitlines():
        w = line.split()
        # 任务行：名字 优先级 cpu 栈余量，例如 "imu  40  0.3  1200"
        if len(w) == 4 and w[1].isdigit() and w[3].isdigit():
            tasks[w[0]] = (float(w[2]), int(w[3]))
        elif line.startswith("cpu_load="):
            summary = {k: int(v) for k, v in KV.findall(line)}
            m = re.search(r"cpu_load=(\d+\.\d)", line)
            if m:
                summary["cpu_load_x10"] = int(float(m.group(1)) * 10)
            m = re.search(r"reset=(\S+)", line)
            if m:
                reset = m.group(1)
    return tasks, summary, reset


def maix_sender(sim: maix_sim.Sim, stop: threading.Event, accel: float) -> None:
    """按协议频率 × accel 发视觉端消息（同 maix_sim.main 的发送循环），直到 stop。

    Args:
        sim: 模拟器。
        stop: 停止标志。
        accel: 频率倍数（1 = 协议频率）。
    """
    t0 = time.monotonic()
    nxt = {mid: t0 for mid in maix_sim.PERIODS_S}
    while not stop.is_set():
        t = time.monotonic()
        for mid, period in maix_sim.PERIODS_S.items():
            if t >= nxt[mid]:
                sim.send(sim.make(mid, maix_sim.now_us()))
                nxt[mid] += period / accel
        time.sleep(maix_sim.SEND_STEP_S)


def nrf_commander(link: Link, stop: threading.Event, hz: float, res: dict[str, int]) -> None:
    """以 hz 交替发 CMD_DRIVE(0, 0) 和 PARAM_GET（带序号、确认重发），统计结果，直到 stop。

    Args:
        link: nRF 链路。
        stop: 停止标志。
        hz: 命令频率。
        res: 输出计数：sent、ok、first_try。
    """
    t0 = time.monotonic()
    i = 0
    while not stop.is_set():
        if i % 2 == 0:
            ok, att, _ = link.send_cmd(nm.CMD_DRIVE, 0, 0)
        else:
            ok, att, _ = link.send_cmd(nm.PARAM_GET, 1 + (i // 2) % 4)
        res["sent"] += 1
        res["ok"] += int(ok)
        res["first_try"] += int(ok and att == 1)
        i += 1
        time.sleep(max(0.0, t0 + i / hz - time.monotonic()))


def main() -> int:
    """运行浸泡测试并打印汇总。

    Returns:
        0：所有错误计数为 0、没有复位；1：有错误或复位；2：串口打不开。
    """
    ap = argparse.ArgumentParser(description="全系统浸泡测试（T15）")
    ap.add_argument("--cli", required=True, help="核心板命令行串口（CH340）")
    ap.add_argument("--data", required=True, help="MIXHUB 串口 A（扮演 MaixCAM2）")
    ap.add_argument("--radio", required=True, help="USB nRF 收发器串口")
    ap.add_argument("--minutes", type=float, default=30.0, help="运行时长（分钟）")
    ap.add_argument("--log", default="soak.log", help="命令行输出日志文件")
    ap.add_argument("--accel", type=float, default=1.0, help="电脑侧流量倍数（加速模式，见文件头），默认 1")
    ap.add_argument("--cmd-hz", type=float, default=None, help="同时发 nRF 命令的频率；加速模式默认 10，正常模式默认不发")
    args = ap.parse_args()
    accel = max(1.0, args.accel)
    cmd_hz = args.cmd_hz if args.cmd_hz is not None else (10.0 if accel > 1.0 else 0.0)
    query_period = max(QUERY_PERIOD_MIN_S, QUERY_PERIOD_S / accel)
    top_every = TOP_EVERY_ACCEL_S if accel > 1.0 else TOP_EVERY_S

    cli = CliPort(args.cli, Path(args.log))
    data = open_port(args.data, maix_sim.DATA_BAUD)
    data.timeout = maix_sim.READ_TIMEOUT_S
    link = Link(open_port(args.radio, 115200))

    # 准备：打开 MaixCAM2 链路并清零三条链路的统计；记下起始状态
    cli.query("vlink on")
    cli.query("vlink reset")
    cli.query("nrf reset")
    start = {c: kv_lines(cli.query(c)) for c in ("i2c", "imu", "tof", "wdg")}
    iwdg0 = start["wdg"].get("wdg", {}).get("iwdg_resets", 0)
    data.reset_input_buffer()
    sim = maix_sim.Sim(data)
    stop = threading.Event()
    cmd_res = {"sent": 0, "ok": 0, "first_try": 0}
    threads = [threading.Thread(target=sim.rx_loop, daemon=True),
               threading.Thread(target=maix_sender, args=(sim, stop, accel), daemon=True)]
    if cmd_hz > 0:
        threads.append(threading.Thread(target=nrf_commander, args=(link, stop, cmd_hz, cmd_res), daemon=True))
    for th in threads:
        th.start()

    # 运行：每秒一条只读查询，定期 top；记录每个任务栈余量的最小值和 CPU 负载的范围
    t0 = time.monotonic()
    duration = args.minutes * 60.0
    stack_min: dict[str, int] = {}
    cpu_max: dict[str, float] = {}
    loads: list[float] = []
    heap_min = 1 << 30
    heap_free: list[int] = []
    next_top = t0
    next_q = t0
    next_report = t0 + REPORT_EVERY_S
    i = 0
    while (t := time.monotonic()) - t0 < duration:
        # 到点查 top，否则轮流发一条只读查询
        if t >= next_top:
            tasks, summ, _ = parse_top(cli.query(f"top {TOP_WINDOW_MS}", CLI_TIMEOUT_S + TOP_WINDOW_MS / 1000))
            for name, (cpu, stk) in tasks.items():
                stack_min[name] = min(stack_min.get(name, stk), stk)
                cpu_max[name] = max(cpu_max.get(name, cpu), cpu)
            if "cpu_load_x10" in summ:
                loads.append(summ["cpu_load_x10"] / 10)
            heap_min = min(heap_min, summ.get("heap_min", heap_min))
            if "heap_free" in summ:
                heap_free.append(summ["heap_free"])
            next_top += top_every
        else:
            cli.query(QUERIES[i % len(QUERIES)])
            i += 1
        if t >= next_report:
            print(f"[soak] {t - t0:.0f} s", flush=True)
            next_report += REPORT_EVERY_S
        # 按绝对时间排下一次（top 阻塞约 1 s，之后自然补上节拍）
        next_q += query_period
        time.sleep(max(0.0, next_q - time.monotonic()))
    elapsed = time.monotonic() - t0

    # 收尾：停 maix 发送 → 等在途帧 → 读一遍全部统计
    sim.answer = False
    stop.set()
    time.sleep(maix_sim.TAIL_S)
    end = {c: kv_lines(cli.query(c)) for c in ("i2c", "imu", "tof", "vlink", "nrf", "bat", "uptime")}
    top_text = cli.query(f"top {TOP_WINDOW_MS}", CLI_TIMEOUT_S + TOP_WINDOW_MS / 1000)
    tasks, summ, reset = parse_top(top_text)
    for name, (cpu, stk) in tasks.items():
        stack_min[name] = min(stack_min.get(name, stk), stk)
    time.sleep(maix_sim.TAIL_S)
    sim.stop.set()
    for th in threads:
        th.join(timeout=JOIN_TIMEOUT_S)
    link.close()
    link.ser.close()
    data.close()
    cli.close()

    # ---- 汇总 ----
    print(f"[soak] ran {elapsed / 60:.1f} min, accel x{accel:g}, cli every {query_period:.2f} s, nrf cmd {cmd_hz:g} Hz")
    print("[soak] stack_free_min_B: " + " ".join(f"{k}={v}" for k, v in sorted(stack_min.items())))
    print("[soak] cpu_max_%: " + " ".join(f"{k}={v:.1f}" for k, v in sorted(cpu_max.items())))
    if loads:
        print(f"[soak] cpu_load % min/avg/max = {min(loads):.1f}/{sum(loads) / len(loads):.1f}/{max(loads):.1f} "
              f"(n={len(loads)}) heap_min={heap_min}")
    print(f"[soak] reset={reset} iwdg_resets {iwdg0} -> {summ.get('iwdg_resets', -1)} uptime_s={summ.get('uptime_s', -1)}")
    errors = 0
    # I²C：两条总线的失败计数（运行期间的增量）
    for bus in ("bus1", "bus2"):
        a, b = start["i2c"].get(bus, {}), end["i2c"].get(bus, {})
        d = {k: b.get(k, 0) - a.get(k, 0) for k in ("xfers", "nacks", "errors", "timeouts", "recovers")}
        print(f"[soak] i2c {bus}: " + " ".join(f"{k}={v}" for k, v in d.items()))
        errors += d["nacks"] + d["errors"] + d["timeouts"]
    # 传感器：样本、错误、速率
    for s in ("imu", "tof"):
        a, b = start[s].get(s, {}), end[s].get(s, {})
        n = b.get("samples", 0) - a.get("samples", 0)
        e = b.get("errors", 0) - a.get("errors", 0)
        print(f"[soak] {s}: samples={n} ({n / elapsed:.1f}/s) errors={e} dups={b.get('dups', 0) - a.get('dups', 0)} "
              f"onlines={b.get('onlines', 0)} read_us_max={b.get('read_us_max', 0)}")
        errors += e
    # MaixCAM2 链路：两个方向
    vf = end["vlink"].get("vlink frames", {})
    vt = end["vlink"].get("vlink tx", {})
    st = sim.rx.stats
    up_sent = sum(sim.sent.values())
    v_err = sum(vf.get(k, 0) for k in ("lost", "crc_err", "ver_err", "unknown", "len_mismatch")) + vt.get("fail", 0)
    d_err = st.lost_frames + st.crc_errors + st.ver_errors + sim.bad_payload
    print(f"[soak] maix up: pc_sent={up_sent} ({up_sent / elapsed:.0f}/s) mcu_good={vf.get('good', 0)} "
          f"lost={vf.get('lost', 0)} crc={vf.get('crc_err', 0)}; down: mcu_sent={vt.get('frames', 0)} "
          f"pc_good={st.good_frames} ({st.good_frames / elapsed:.0f}/s) lost={st.lost_frames} crc={st.crc_errors}")
    errors += v_err + d_err
    # nRF：PC 按帧序号统计的丢帧 + 车端发送失败、收包错误
    ns = link.rx.stats
    nl = end["nrf"].get("nrf link", {})
    nt = end["nrf"].get("nrf tx", {})
    n_tlm = link.counts[nm.TLM_STATE]
    print(f"[soak] nrf: pc_tlm={n_tlm} ({n_tlm / elapsed:.1f}/s) lost_by_seq={ns.lost_frames} crc={ns.crc_errors} "
          f"car_tx_fail={nt.get('fail', 0)} car_rx_crc={nl.get('crc_err', 0)}")
    errors += ns.lost_frames + ns.crc_errors + nt.get("fail", 0)
    # 复位：运行期间看门狗复位次数的增量；另外 uptime 比运行时间短也说明中途复位过（任何原因）
    # nRF 命令：最终失败计入错误
    if cmd_res["sent"]:
        print(f"[soak] nrf cmd: sent={cmd_res['sent']} first_try={cmd_res['first_try']} "
              f"({cmd_res['first_try'] / cmd_res['sent'] * 100:.2f}%) final_ok={cmd_res['ok']} "
              f"failed={cmd_res['sent'] - cmd_res['ok']}")
        errors += cmd_res["sent"] - cmd_res["ok"]
    # 堆趋势：第一次 top 之后堆余量不应下降（下降 = 有泄漏；分配都在启动时完成）
    if len(heap_free) >= 2:
        drop = heap_free[1] - min(heap_free[1:])
        print(f"[soak] heap_free samples={len(heap_free)} first={heap_free[0]} last={heap_free[-1]} "
              f"drop_after_first={drop}")
        errors += 1 if drop > 0 else 0
    resets = summ.get("iwdg_resets", 0) - iwdg0 + (0 if summ.get("uptime_s", 0) >= elapsed else 1)
    ok = errors == 0 and resets == 0
    print("[soak] " + ("PASS: all error counters zero, no reset" if ok else f"FAIL: errors={errors} resets={resets}"))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
