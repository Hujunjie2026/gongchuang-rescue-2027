"""PC 每轮归档摘要。字段依据 run_store.h 的介质和 RUN_END_*，时间由调用方提供。

在原件和回执校验后调用 build_run_summary、write_run_summary。离线查看所有本地轮次：
python Code/Tools/archive_catalog.py DIR。此模块只访问 PC 文件系统。
"""
from __future__ import annotations

import argparse
from collections.abc import Iterator
from datetime import datetime, timedelta, timezone
import json
import os
from pathlib import Path
import re
import sys
import tempfile
from typing import TypedDict


BEIJING = timezone(timedelta(hours=8))
EPOCH = datetime(1970, 1, 1, tzinfo=timezone.utc)
RECOVERED = 0x08
END_FLAGS = {1: "提前结束", 2: "介质已满", 4: "写入背压", RECOVERED: "未封轮恢复",
             16: "收到停止请求", 32: "介质读写错误"}
RUN_DIR = re.compile(r"(tf-run|run)-([0-9a-fA-F]{8})")


class Display(TypedDict):
    """本地摘要与终端共用的中文显示值；绝对时刻采用带 +08:00 的 ISO 8601。"""

    medium: str
    start: str
    stop: str
    duration: str
    size: str
    end: str


class RunSummary(TypedDict):
    """可直接 JSON 序列化的一轮；数值单位见字段名，None 序列化为 null。"""

    schema_version: int
    run_id: int
    medium: int | None
    size_bytes: int
    partial: bool
    flags: int | None
    start_unix_ms: int | None
    stop_unix_ms: int | None
    start_uptime_ms: int | None
    stop_uptime_ms: int | None
    duration_ms: int | None
    display: Display


def _duration(ms: int) -> str:
    """将非负毫秒显示为 时:分:秒.毫秒，跨天时小时数继续累计。"""
    seconds, millis = divmod(ms, 1000)
    minutes, seconds = divmod(seconds, 60)
    hours, minutes = divmod(minutes, 60)
    return f"{hours:02}:{minutes:02}:{seconds:02}.{millis:03}"


def _instant(unix_ms: int | None, uptime_ms: int | None) -> str:
    """优先显示明确提供的 Unix 毫秒；只有主控时标时标明起算点。"""
    if unix_ms is not None:
        try:
            return (EPOCH + timedelta(milliseconds=unix_ms)).astimezone(BEIJING).isoformat(
                timespec="milliseconds")
        except OverflowError as exc:
            raise ValueError("绝对时刻超出 datetime 支持范围") from exc
    if uptime_ms is not None:
        return f"主控启动后 +{_duration(uptime_ms)}"
    return "未知"


def _size(size_bytes: int) -> str:
    """以 IEC 的 1024 进位显示 uint64 原件长度，同时保留精确字节数。"""
    if size_bytes < 1024:
        return f"{size_bytes} B"
    exponent = (size_bytes.bit_length() - 1) // 10
    unit = ("B", "KiB", "MiB", "GiB", "TiB", "PiB", "EiB")[exponent]
    return f"{size_bytes / (1024 ** exponent):.2f} {unit}（{size_bytes} B）"


def _end(partial: bool, flags: int | None) -> str:
    """解释 run_store.h 的组合位；老回执和未知扩展位保留各自含义。"""
    state = "部分记录" if partial else "完整记录"
    if flags is None:
        return f"{state}，结束标志未知"
    if not flags and not partial:
        return f"{state}，正常结束（0x00）"
    names = [label for bit, label in END_FLAGS.items() if flags & bit]
    unknown_bits = flags & ~sum(END_FLAGS)
    if unknown_bits:
        names.append(f"未知位 0x{unknown_bits:02X}")
    return f"{state}，0x{flags:02X}（{'、'.join(names) or '无结束原因位'}）"


def build_run_summary(*, run_id: int, size_bytes: int, partial: bool, flags: int | None = None,
                      medium: int | None = None, start_unix_ms: int | None = None,
                      stop_unix_ms: int | None = None, start_uptime_ms: int | None = None,
                      stop_uptime_ms: int | None = None, duration_ms: int | None = None) -> RunSummary:
    """由单轮已知事实生成 JSON 摘要。轮号为非零 uint32，长度为 uint64 B，标志为 uint8。

    medium 沿用 STATUS（1=NOR，2=TF，None=未报告）。绝对时间为 Unix 毫秒，相对时间
    为同一次主控启动以来的毫秒；缺失传 None。调用方应传实际起止，不能传导出时间或末样本时间。
    duration_ms 是已知的实际运行时长。未声明时优先用同一启动的相对时标相减，再考虑绝对时标。
    未封轮恢复时停止时刻与完整运行时长均未知。纯函数，无 I/O。
    """
    if type(run_id) is not int or not 0 < run_id < 1 << 32:
        raise ValueError("轮号须为非零 uint32")
    if type(size_bytes) is not int or not 0 <= size_bytes < 1 << 64:
        raise ValueError("原件长度须为 uint64 字节数")
    if type(partial) is not bool:
        raise ValueError("partial 须为布尔值")
    if flags is not None and (type(flags) is not int or not 0 <= flags <= 255):
        raise ValueError("结束标志须为 uint8")
    if medium is not None and (type(medium) is not int or medium not in (1, 2)):
        raise ValueError("归档介质应为 NOR、TF 或未知")
    for value in (start_unix_ms, stop_unix_ms, start_uptime_ms, stop_uptime_ms, duration_ms):
        if value is not None and (type(value) is not int or value < 0):
            raise ValueError("时间字段须为非负整数毫秒或 None")

    recovered = flags is not None and bool(flags & RECOVERED)
    if recovered:
        # 恢复的是掉电或复位前的有效前缀，末样本、重启和导出均不能给出实际停止时刻。
        stop_unix_ms = stop_uptime_ms = duration_ms = None
    elif duration_ms is None:
        for start, stop in ((start_uptime_ms, stop_uptime_ms), (start_unix_ms, stop_unix_ms)):
            if start is not None and stop is not None and stop >= start:
                duration_ms = stop - start
                break

    display: Display = {
        "medium": {1: "NOR", 2: "TF"}.get(medium, "未知介质"),
        "start": _instant(start_unix_ms, start_uptime_ms),
        "stop": "未知（掉电或复位前未封轮）" if recovered else _instant(stop_unix_ms, stop_uptime_ms),
        "duration": "未知" if duration_ms is None else _duration(duration_ms),
        "size": _size(size_bytes),
        "end": _end(partial, flags),
    }
    return RunSummary(schema_version=1, run_id=run_id, medium=medium, size_bytes=size_bytes,
                      partial=partial, flags=flags, start_unix_ms=start_unix_ms, stop_unix_ms=stop_unix_ms,
                      start_uptime_ms=start_uptime_ms, stop_uptime_ms=stop_uptime_ms,
                      duration_ms=duration_ms, display=display)


def format_run_line(summary: RunSummary) -> str:
    """把一轮摘要排成终端一行，直接复用本地 JSON 的显示值。"""
    d = summary["display"]
    return (f'{d["medium"]} 轮 {summary["run_id"]:08X}  开始 {d["start"]}  停止 {d["stop"]}'
            f'  时长 {d["duration"]}  原件 {d["size"]}  {d["end"]}')


def _check_directory(run_dir: Path, summary: RunSummary) -> None:
    """校对轮目录中的介质和轮号，避免同号 TF 与旧 NOR 混写。"""
    match = RUN_DIR.fullmatch(run_dir.name)
    if (not match or int(match[2], 16) != summary["run_id"] or
            (match[1] == "tf-run") != (summary["medium"] == 2)):
        raise ValueError(f"目录与摘要轮号或介质不符：{run_dir}")


def write_run_summary(run_dir: Path, summary: RunSummary) -> Path:
    """在已校验原件的本轮目录原子发布 UTF-8 摘要。调用方负责原件、回执及同轮导出锁。"""
    _check_directory(run_dir, summary)
    dest = run_dir / "summary.json"
    data = (json.dumps(summary, ensure_ascii=False, indent=2) + "\n").encode("utf-8")
    out = tempfile.NamedTemporaryFile(dir=run_dir, delete=False)
    temp = Path(out.name)
    try:
        with out:
            out.write(data)
            out.flush()
            os.fsync(out.fileno())
        # Windows rename 和 POSIX link 均在同目录完整发布，同时禁止覆盖已有轮次摘要。
        try:
            if os.name == "nt":
                temp.rename(dest)
            else:
                os.link(temp, dest)
        except FileExistsError:
            if json.loads(dest.read_bytes()) != summary:
                raise ValueError(f"已有摘要与本次轮次信息不同：{dest}")
    finally:
        temp.unlink(missing_ok=True)
    return dest


def _summary_files(root: Path) -> Iterator[Path]:
    """按目录名稳定列举一级轮目录，只取已发布的 summary.json。"""
    for directory in sorted(root.iterdir()):
        if RUN_DIR.fullmatch(directory.name) and directory.is_dir():
            path = directory / "summary.json"
            if path.is_file():
                yield path


def _load(path: Path) -> RunSummary:
    """读取单轮事实并按当前格式生成显示字段；错误附原路径，便于定位。"""
    try:
        record = json.loads(path.read_bytes())
        if not isinstance(record, dict):
            raise ValueError("摘要必须是 JSON 对象")
        version = record.pop("schema_version", None)
        if type(version) is not int or version != 1:
            raise ValueError("未知的摘要格式版本")
        record.pop("display", None)
        summary = build_run_summary(**record)
        _check_directory(path.parent, summary)
        return summary
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{path}：{exc}") from exc


def iter_run_summaries(root: Path) -> Iterator[RunSummary]:
    """遍历 PC 根目录下所有 TF 和旧 NOR 摘要；遇坏文件抛出含路径的异常。"""
    for path in _summary_files(root):
        yield _load(path)


def main(argv: list[str] | None = None) -> int:
    """离线打印 PC 已归档轮次。单轮损坏继续列下一轮，存在读取错误时返回 1。"""
    parser = argparse.ArgumentParser(description="列出 PC 本地的每轮归档摘要")
    parser.add_argument("directory", type=Path, help="含 tf-run-XXXXXXXX 或 run-XXXXXXXX 的目录")
    directory = parser.parse_args(argv).directory
    result = 0
    try:
        for path in _summary_files(directory):
            try:
                print(format_run_line(_load(path)))
            except (OSError, ValueError) as exc:
                print(exc, file=sys.stderr)
                result = 1
    except OSError as exc:
        print(exc, file=sys.stderr)
        return 1
    return result


if __name__ == "__main__":
    sys.exit(main())
