"""COM3 多轮归档终端。默认 watch ./runs；sync 单次导出，list 查看车端，list --local DIR 查看 PC。

轮号、介质和结束原因见 run_store.h，线序与原件校验由 wired_run 管理。
watch/sync 只导出封轮记录；删除须显式运行 commit。
"""
from __future__ import annotations

import argparse
from contextlib import contextmanager
from dataclasses import dataclass
import math
import os
from pathlib import Path
import shutil
import sys
import tempfile
import time
from typing import Iterator

import serial

import archive_catalog as catalog
import wired_run as wired
from nrf_run import _publish, _run_lock, _sync_directory, _verify

DEFAULT_ROOT = Path("runs")
POLL_SECONDS = 2.0  # 空闲探测及断线重连间隔，避免串口不存在或任务运行时快速轮询。
SYNC_ATTEMPTS = 3  # 单次同步的最大连接次数；持续 watch 等到用户退出。
Times = dict[str, int | None]


def _stem(run_id: int, medium: int | None) -> str:
    """按有线原件的文件名约定区分同号 TF 和 NOR；老固件使用 run 前缀。"""
    return f"{'tf-run' if medium == 2 else 'run'}-{run_id:08x}"


def _summary(info: wired.Status, times: Times) -> catalog.RunSummary:
    """把封轮描述转换成可显示、可发布的同一份摘要；未知时标留空。"""
    return catalog.build_run_summary(run_id=info.id, medium=info.medium, size_bytes=info.size,
                                     partial=info.partial, flags=info.flags, **times)


@dataclass
class Verified:
    """仅缓存已完整导出的一轮。重新启动程序后仍由公共导出函数从磁盘复验。"""

    info: wired.Status
    summary: catalog.RunSummary
    stamps: list[tuple[int, int, int, int]]


def _signature(raw: Path) -> list[tuple[int, int, int, int]]:
    """比较文件身份、字节数和纳秒级修改时间；读取导致的访问时间变化不影响去重。"""
    paths = (raw, raw.with_suffix(".wired.json"), raw.parent / "summary.json")
    return [(s.st_ino, s.st_size, s.st_mtime_ns, s.st_ctime_ns) for s in map(Path.stat, paths)]


def _reuse_flat(original: Path, dest: Path, info: wired.Status) -> None:
    """迁移旧平铺目录时复用完整原件。仅发布经回读验长及 CRC 的独立副本。"""
    if not original.is_file() or dest.exists():
        return
    dest.parent.mkdir(parents=True, exist_ok=True)
    _sync_directory(dest.parent.parent)
    with _run_lock(dest.with_suffix(".wired.lock")):
        if dest.exists():
            return
        temp = tempfile.NamedTemporaryFile(dir=dest.parent, delete=False)
        path = Path(temp.name)
        try:
            with temp:
                with original.open("rb") as src:
                    shutil.copyfileobj(src, temp)
                temp.flush()
                os.fsync(temp.fileno())
                if not _verify(temp, info.size, info.crc):
                    raise wired.ArchiveError(f"旧目录同名原件与车端长度或 CRC 不符 {original}")
            _publish(path, dest)
        finally:
            path.unlink(missing_ok=True)


def archive_one(link: wired.Link, root: Path, info: wired.Status, times: Times,
                verified: dict[Path, Verified]) -> Path:
    """导出指定 READY 轮。原件和回执通过公共校验后，在同轮锁内发布摘要。"""
    if info.state != wired.READY:
        raise wired.ArchiveError(f"轮次尚未封存 {info}")
    summary = _summary(info, times)
    stem = _stem(info.id, info.medium)
    directory = root / stem
    raw = directory / (stem + ".bin")
    previous = verified.get(raw)
    if previous and previous.info == info and previous.summary == summary:
        try:
            if _signature(raw) == previous.stamps:
                return raw
        except FileNotFoundError:
            pass  # 只有正式原件、回执和摘要同时存在才能跳过本轮。
    _reuse_flat(root / raw.name, raw, info)
    dest = wired.export(link, directory, info.id, info=info)
    with _run_lock(dest.with_suffix(".wired.lock")):
        catalog.write_run_summary(directory, summary)
        _sync_directory(directory)
        verified[raw] = Verified(info, summary, _signature(dest))
    print(f"{catalog.format_run_line(summary)}  {dest}", flush=True)
    return dest


def _report_skipped(run_ids: list[int]) -> None:
    """扫描结束后向标准错误列出本次清单损坏的全部轮号。"""
    if run_ids:
        ids = ", ".join(f"0x{run_id:08x}" for run_id in run_ids)
        print(f"已跳过清单损坏的轮次：{ids}", file=sys.stderr, flush=True)


def sync_runs(link: wired.Link, root: Path, verified: dict[Path, Verified]) -> bool:
    """逐轮导出。单轮 READ 错误或本地校验失败保留断点，串口中断交由外层重连。"""
    ok = True
    for info, times in link.runs():
        try:
            archive_one(link, root, info, times, verified)
        except (serial.SerialException, TimeoutError):
            raise
        except (ValueError, OSError) as exc:
            if isinstance(exc, wired.CommandError) and exc.reason != "READ":
                raise
            print(f"{_stem(info.id, info.medium)}：{exc}", file=sys.stderr, flush=True)
            ok = False
    _report_skipped(link.skipped_ids)
    return ok and not link.skipped_ids


@contextmanager
def _connect(port_name: str) -> Iterator[wired.Link]:
    """打开一个禁用 DTR/RTS 的有线会话；任意退出路径均释放串口。"""
    with wired.open_port(port_name, wired.DEFAULT_BAUD) as port:
        port.write_timeout = wired.IO_WAIT_S
        yield wired.Link(port)


def _watch_or_sync(port: str, root: Path, interval: float, watch: bool) -> int:
    """每条新连接校时一次。连续观察忙碌车辆时保留会话；传输中断后从已落盘偏移续读。"""
    verified: dict[Path, Verified] = {}
    attempts = 0
    last_error = ""
    while watch or attempts < SYNC_ATTEMPTS:
        attempts += 1
        try:
            with _connect(port) as link:
                try:
                    link.sync_clock()
                except wired.CommandError as exc:
                    if exc.reason not in ("ARGS", "OP"):
                        raise
                    print("固件不支持校时，使用车端可用的时标。", file=sys.stderr)
                while True:
                    try:
                        ok = sync_runs(link, root, verified)
                    except wired.CommandError as exc:
                        if not watch or exc.reason not in ("BUSY", "LIST"):
                            raise
                        # 换卡时目录游标可暂时失效，下一次扫描从头枚举。
                        if exc.reason == "LIST" and str(exc) != last_error:
                            print(exc, file=sys.stderr, flush=True)
                        last_error = str(exc)
                    else:
                        if last_error:
                            print(f"{port} 已恢复目录扫描。", file=sys.stderr, flush=True)
                            last_error = ""
                        if not watch:
                            return 0 if ok else 1
                    time.sleep(interval)
        except (serial.SerialException, TimeoutError) as exc:
            message = f"{port} 通信中断：{exc}"
            if message != last_error:
                print(message, file=sys.stderr, flush=True)
            last_error = message
        if watch or attempts < SYNC_ATTEMPTS:
            time.sleep(interval)
    return 1


def _status(link: wired.Link) -> None:
    """保留原 status 的状态行，仅读 STATUS 单个命令。"""
    info = link.status()
    tf = wired.TF_STATES[link.tf_state] if link.tf_state in range(len(wired.TF_STATES)) else "unknown"
    print(("EMPTY", "WRITING", "READY", "FAULT")[info.state], f"id=0x{info.id:08x}",
          f"bytes={info.size} crc32={info.crc:08x} partial={info.partial}",
          f"flags={info.flags:#04x}" if info.flags is not None else "flags=unknown",
          f"medium={wired.MEDIA_NAMES.get(info.medium, 'legacy')} tf={tf}")


def main_cli(argv: list[str] | None = None) -> int:
    """COM3 入口。无子命令时持续观察；一次性命令成功返回 0，失败返回 1。"""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default="COM3", help="有线主控端口，默认 COM3")
    subs = parser.add_subparsers(dest="op")
    subs.add_parser("status", help="兼容旧固件的单槽状态")
    for name, help_text in (("watch", "持续导出，插拔后自动重连"), ("sync", "导出当前全部已封轮")):
        sub = subs.add_parser(name, aliases=["connect"] if name == "watch" else [], help=help_text)
        sub.add_argument("directory", type=Path, nargs="?", default=DEFAULT_ROOT)
        sub.add_argument("--interval", type=float, default=POLL_SECONDS, help="轮询或重连间隔，单位秒")
    listing = subs.add_parser("list", help="通过 COM3 列车端封轮，或离线查看 PC 摘要")
    listing.add_argument("--local", type=Path, nargs="?", const=DEFAULT_ROOT, metavar="DIR")
    for name in ("export", "commit"):
        sub = subs.add_parser(name)
        sub.add_argument("directory", type=Path)
        sub.add_argument("--run-id", type=wired.run_number, required=name == "commit")
        sub.add_argument("--medium", choices=("nor", "tf"))
        if name == "commit":
            sub.add_argument("--allow-partial", action="store_true")
    args = parser.parse_args(argv)
    try:
        if args.op in (None, "watch", "connect", "sync"):
            interval = getattr(args, "interval", POLL_SECONDS)
            if not math.isfinite(interval) or interval <= 0:
                parser.error("--interval 须为有限正秒数")
            return _watch_or_sync(args.port, getattr(args, "directory", DEFAULT_ROOT), interval, args.op != "sync")
        if args.op == "list" and args.local is not None:
            return catalog.main([str(args.local)])
        if args.op == "export" and args.medium and args.run_id is None:
            parser.error("指定 --medium 时须同时给出 --run-id")
        with _connect(args.port) as link:
            if args.op == "list":
                for info, times in link.runs():
                    print(catalog.format_run_line(_summary(info, times)))
                _report_skipped(link.skipped_ids)
                return 1 if link.skipped_ids else 0
            elif args.op == "status":
                _status(link)
            elif args.op == "export":
                run_id, medium = args.run_id, {"nor": 1, "tf": 2}.get(args.medium)
                if run_id is None:
                    current = link.status()
                    if current.state != wired.READY:
                        raise wired.ArchiveError(f"没有可导出的 READY 轮：{current}")
                    run_id, medium = current.id, current.medium
                info, times = link.info(run_id, medium)
                archive_one(link, args.directory, info, times, {})
            else:
                wired.commit(link, args.directory, args.run_id, args.allow_partial, args.medium)
                print(f"已确认归档 0x{args.run_id:08x}")
    except KeyboardInterrupt:
        return 0 if args.op in (None, "watch", "connect") else 130
    except (OSError, ValueError, KeyError) as exc:
        print(str(exc), file=sys.stderr)
        return 1
    return 0
