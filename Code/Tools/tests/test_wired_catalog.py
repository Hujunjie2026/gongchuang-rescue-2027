"""COM3 多轮目录调度回归。模拟车端响应，导出、回执与摘要在临时目录走真实实现。"""
from __future__ import annotations

from collections import Counter
from contextlib import contextmanager
import json
from pathlib import Path
import sys
from unittest.mock import Mock
import zlib

import pytest
import serial

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import wired_catalog as cli
import wired_run as wired


class Board:
    """按介质及轮号提供不可变原件，可在指定偏移模拟一次拔线。"""

    def __init__(self) -> None:
        self.data: dict[tuple[int, int], bytes] = {}
        self.reads: list[tuple[int, int, int]] = []
        self.bad_entries: set[tuple[int, int]] = set()
        self.skipped_ids: list[int] = []
        self.clocks = self.scans = 0
        self.disconnect: tuple[int, int, int] | None = None

    def sync_clock(self) -> None:
        self.clocks += 1

    def info(self, run_id: int, medium: int | None = None) -> tuple[wired.Status, cli.Times]:
        keys = [k for k in self.data if k[1] == run_id and medium in (None, k[0])]
        if len(keys) != 1:
            raise wired.CommandError("INFO", "AMBIGUOUS")
        source, _ = keys[0]
        data = self.data[keys[0]]
        return (wired.Status(wired.READY, run_id, len(data), zlib.crc32(data), False, 0, source),
                {"start_uptime_ms": 120, "stop_uptime_ms": 4321, "start_unix_ms": None,
                 "stop_unix_ms": None, "duration_ms": 4201})

    def runs(self):
        self.scans += 1
        self.skipped_ids.clear()
        for medium, run_id in self.data:
            if (medium, run_id) in self.bad_entries:
                self.skipped_ids.append(run_id)
                continue
            yield self.info(run_id, medium)

    def read(self, run_id: int, offset: int, size: int, medium: int) -> bytes:
        key = medium, run_id, offset
        self.reads.append(key)
        if key == self.disconnect:
            self.disconnect = None
            raise serial.SerialException("模拟拔出")
        return self.data[medium, run_id][offset:offset + size]

    def status(self) -> wired.Status:
        medium, run_id = next(iter(self.data))
        return self.info(run_id, medium)[0]


def plug(monkeypatch: pytest.MonkeyPatch, board: Board) -> list[str]:
    """记录每次连接，真实串口入口若被误用即失败。"""
    opened: list[str] = []

    @contextmanager
    def connect(port: str):
        opened.append(port)
        yield board

    monkeypatch.setattr(cli, "_connect", connect)
    monkeypatch.setattr(wired, "open_port", lambda *_: pytest.fail("测试触及真实串口"))
    return opened


def test_watch_default_reconnect_and_more_rounds(monkeypatch: pytest.MonkeyPatch, tmp_path: Path) -> None:
    """A 导出后 B 中途掉线，复连续 B。保持连接时后来出现同号 NOR，三份各自归档。"""
    board = Board()
    board.data = {(2, 10): b"A", (2, 11): b"B" * 260}
    board.disconnect = 2, 11, wired.CHUNK
    opened = plug(monkeypatch, board)
    monkeypatch.chdir(tmp_path)

    def advance(_: float) -> None:
        if board.scans == 2:
            board.data[1, 10] = b"N"
        if board.scans >= 4:
            raise KeyboardInterrupt()

    monkeypatch.setattr(cli.time, "sleep", advance)
    assert cli.main_cli([]) == 0
    assert (opened, board.clocks, board.scans) == (["COM3", "COM3"], 2, 4)
    counts = Counter(board.reads)
    assert counts[(2, 11, 0)] == counts[(2, 10, 0)] == counts[(1, 10, 0)] == 1
    assert counts[(2, 11, wired.CHUNK)] == 2
    for (medium, run_id), data in board.data.items():
        stem = cli._stem(run_id, medium)
        folder = tmp_path / "runs" / stem
        assert (folder / (stem + ".bin")).read_bytes() == data
        assert json.loads((folder / (stem + ".wired.json")).read_bytes())["crc"] == zlib.crc32(data)
        summary = json.loads((folder / "summary.json").read_bytes())
        assert (summary["run_id"], summary["medium"], summary["duration_ms"]) == (run_id, medium, 4201)


def test_online_list_and_offline_list(monkeypatch: pytest.MonkeyPatch, tmp_path: Path,
                                      capsys: pytest.CaptureFixture[str]) -> None:
    """在线列表不下载也不校时，离线列表逐行显示同样的摘要，全程不开串口。"""
    board = Board()
    board.data = {(1, 9): b"nor", (2, 9): b"tf"}
    opened = plug(monkeypatch, board)
    assert cli.main_cli(["list"]) == 0
    online = capsys.readouterr().out
    assert len(online.splitlines()) == 2 and "00:00:04.201" in online
    assert not board.reads and not board.clocks
    assert cli.main_cli(["sync", str(tmp_path)]) == 0
    capsys.readouterr()
    assert cli.main_cli(["list", "--local", str(tmp_path)]) == 0
    assert capsys.readouterr().out == online
    assert opened == ["COM3", "COM3"] and board.clocks == 1


@pytest.mark.parametrize("mode", ["sync", "list", "watch"])
def test_skipped_ids_after_scan(monkeypatch: pytest.MonkeyPatch, tmp_path: Path,
                                capsys: pytest.CaptureFixture[str], mode: str) -> None:
    """两条坏清单分处扫描中间与末尾；健康项照常处理，下次扫描可补导恢复的轮次。"""
    board = Board()
    board.data = {(2, i): bytes([i]) for i in (10, 11, 12, 13)}
    board.bad_entries = {(2, 11), (2, 13)}
    opened = plug(monkeypatch, board)
    monkeypatch.setattr(wired, "commit", lambda *args: pytest.fail("扫描触发删除"))
    errors = []

    def finish_scan(_: float) -> None:
        errors.append(capsys.readouterr().err)
        if board.scans == 1:
            assert board.reads == [(2, 10, 0), (2, 12, 0)]
            board.bad_entries.clear()
        else:
            raise KeyboardInterrupt()

    monkeypatch.setattr(cli.time, "sleep", finish_scan)
    args = [mode] if mode == "list" else [mode, str(tmp_path)]
    assert cli.main_cli(args) == (0 if mode == "watch" else 1)
    output = capsys.readouterr()
    diagnostic = errors[0] if mode == "watch" else output.err
    assert "0x0000000b" in diagnostic and "0x0000000d" in diagnostic
    if mode == "list":
        assert len(output.out.splitlines()) == 2 and not board.reads
        assert not list(tmp_path.iterdir())
    else:
        expected = [10, 12, 11, 13] if mode == "watch" else [10, 12]
        assert board.reads == [(2, i, 0) for i in expected]
        assert {p.parent.name for p in tmp_path.glob("*/summary.json")} == {
            f"tf-run-{i:08x}" for i in expected}
    if mode == "watch":
        assert len(errors) == 2 and not errors[1] and not board.skipped_ids
        assert opened == ["COM3"] and board.clocks == 1


def test_legacy_export_and_commit_layout(monkeypatch: pytest.MonkeyPatch, tmp_path: Path) -> None:
    """旧 export 走独立目录并补摘要，既有平铺原件可复用；跨介质同号确认需显式选择。"""
    board = Board()
    board.data = {(1, 7): b"old", (2, 7): b"card"}
    plug(monkeypatch, board)
    old = tmp_path / "run-00000007.bin"
    old.write_bytes(b"old")
    assert cli.main_cli(["export", str(tmp_path)]) == 0
    assert not board.reads and old.read_bytes() == b"old"
    assert cli.main_cli(["export", str(tmp_path), "--run-id", "7"]) == 1
    assert cli.main_cli(["export", str(tmp_path), "--run-id", "7", "--medium", "tf"]) == 0
    # 走正式 commit 到串口边界，检查目标介质与轮号，不在 CLI 重做原件选择。
    request = Mock(side_effect=lambda op, *args: [f"{v:08x}" for v in args[:-1]])
    monkeypatch.setattr(board, "request", request, raising=False)
    args = ["commit", str(tmp_path), "--run-id", "7"]
    assert cli.main_cli(args) == 1
    request.assert_not_called()
    assert cli.main_cli([*args, "--medium", "tf", "--allow-partial"]) == 0
    assert request.call_args.args[:5] == ("COMMIT", 7, 4, zlib.crc32(b"card"), 2)
    legacy = tmp_path / "flat"
    legacy.mkdir()
    (legacy / old.name).write_bytes(b"old")
    receipt = old.with_suffix(".wired.json").name
    (legacy / receipt).write_bytes((tmp_path / old.stem / receipt).read_bytes())
    assert cli.main_cli(["commit", str(legacy), "--run-id", "7"]) == 0
    assert request.call_args.args[:5] == ("COMMIT", 7, 3, zlib.crc32(b"old"), 1)


@pytest.mark.parametrize("mode", ["watch", "sync"])
def test_card_errors_preserve_other_runs(monkeypatch: pytest.MonkeyPatch, tmp_path: Path,
                                         capsys: pytest.CaptureFixture[str], mode: str) -> None:
    """同次扫描 A 读错后仍导出 B；watch 接着遇目录故障，换卡恢复后续读 A。"""
    board = Board()
    board.data = {(2, 10): b"A" * (wired.CHUNK + 1), (2, 11): b"B"}
    opened = plug(monkeypatch, board)
    read, runs = board.read, board.runs
    def read_card(run_id: int, offset: int, size: int, medium: int) -> bytes:
        if board.scans == 1 and run_id == 10 and offset == wired.CHUNK:
            raise wired.CommandError("EXPORT", "READ")
        return read(run_id, offset, size, medium)

    def scan_card():
        if board.scans == 1:
            board.scans += 1
            raise wired.CommandError("NEXT", "LIST")
        return runs()

    monkeypatch.setattr(board, "read", read_card)
    monkeypatch.setattr(board, "runs", scan_card)
    monkeypatch.setattr(cli.time, "sleep", Mock(side_effect=[None, None, KeyboardInterrupt()]))
    assert cli.main_cli([mode, str(tmp_path)]) == (0 if mode == "watch" else 1)
    assert (tmp_path / "tf-run-0000000b/summary.json").is_file()
    assert (tmp_path / "tf-run-0000000a/summary.json").is_file() == (mode == "watch")
    assert board.reads.count((2, 10, 0)) == board.reads.count((2, 11, 0)) == 1
    errors = capsys.readouterr().err
    assert "tf-run-0000000a" in errors and "ERR READ" in errors
    assert ("ERR LIST" in errors) == (mode == "watch")
    assert opened == ["COM3"] and board.clocks == 1


def test_absent_port_reports_once_per_outage(monkeypatch: pytest.MonkeyPatch, tmp_path: Path,
                                             capsys: pytest.CaptureFixture[str]) -> None:
    """连续找不到端口时只提示一次；成功扫描后再次拔线仍会提示。"""
    board = Board()
    attempts = 0
    @contextmanager
    def connect(port: str):
        nonlocal attempts
        attempts += 1
        if attempts != 4:
            raise serial.SerialException("port missing")
        yield board

    def advance(_: float) -> None:
        if attempts == 6:
            raise KeyboardInterrupt()

    monkeypatch.setattr(cli, "_connect", connect)
    # 第四次打开成功，下一次轮询掉线；其余 sleep 只推进重试。
    scans = Mock(side_effect=[[], serial.SerialException("port missing")])
    monkeypatch.setattr(board, "runs", scans)
    monkeypatch.setattr(cli.time, "sleep", advance)
    assert cli.main_cli(["watch", str(tmp_path)]) == 0
    assert attempts == 6 and scans.call_count == 2 and board.clocks == 1
    assert capsys.readouterr().err.count("port missing") == 2


def test_old_clock_and_busy_watch(monkeypatch: pytest.MonkeyPatch, tmp_path: Path) -> None:
    """旧固件拒绝 CLOCK；运行期间 BUSY 后继续同一连接，恢复时未知时刻写 null。"""
    board = Board()
    opened = plug(monkeypatch, board)
    clock = Mock(side_effect=wired.CommandError("CLOCK", "ARGS"))
    monkeypatch.setattr(board, "sync_clock", clock)
    info = wired.Status(wired.READY, 4, 0, 0, True)
    scans = Mock(side_effect=[wired.CommandError("NEXT", "BUSY"), [(info, {})]])
    monkeypatch.setattr(board, "runs", scans)
    monkeypatch.setattr(cli.time, "sleep", Mock(side_effect=[None, KeyboardInterrupt()]))
    assert cli.main_cli(["connect", str(tmp_path)]) == 0
    summary = json.loads((tmp_path / "run-00000004/summary.json").read_bytes())
    assert summary["duration_ms"] is None and summary["medium"] is None
    assert opened == ["COM3"] and clock.call_count == 1 and scans.call_count == 2


def test_missing_summary_repaired_and_modified_raw_detected(tmp_path: Path) -> None:
    """原件校验成功后才允许摘要出现，同进程去重须发现本地删除、冲突及其他完整轮。"""
    board = Board()
    board.data = {(2, 1): b"A"}
    seen = {}
    assert cli.sync_runs(board, tmp_path, seen)
    folder = tmp_path / "tf-run-00000001"
    summary = folder / "summary.json"
    summary.unlink()
    assert cli.sync_runs(board, tmp_path, seen) and summary.exists()
    (folder / (folder.name + ".bin")).write_bytes(b"broken")
    board.data[2, 2] = b"B"
    assert not cli.sync_runs(board, tmp_path, seen)
    assert (tmp_path / "tf-run-00000002/summary.json").is_file()
    assert board.reads == [(2, 1, 0), (2, 2, 0)]
