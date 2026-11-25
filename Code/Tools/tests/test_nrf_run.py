"""经 CLI、实际 Link 接收线程及临时目录检验单轮协议；所有串口均模拟。"""
from __future__ import annotations

import csv
import json
import struct
import sys
import zlib
from pathlib import Path
from queue import Empty, Queue
from unittest.mock import Mock

import pytest

TOOLS = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(TOOLS))
from legacy_radio import nrf_run as run
import nrf_term as term


def snapshot(life: int, size: int = 0, crc: int = 0, count: int = 0) -> bytes:
    """按固件 STATUS 布局独立组装带 partial 标记的 15 字节正文。"""
    return struct.pack("<BBIIB4x", life, int(life == run.READY), size, crc, count)


@pytest.mark.parametrize("previous,now,expected", [(0, 100, 100), (500, 10, 501), (500, 500, 501)])
def test_preload_historical_route(previous: int, now: int, expected: int, monkeypatch: pytest.MonkeyPatch) -> None:
    """真实路线与高水位交叉验证：重连前所有 STEP 均获确认，最后才发 START。"""
    monkeypatch.setattr(run.time, "time", lambda: now)
    route = run.load_route(TOOLS / "plans/t7-route47.json")
    historical = [(3500, 0), (4000, 6500), (3500, -3500), (4500, 7500), (3500, 0), (4500, 7500)] * 2
    assert route == [struct.pack("<hhHh", 800, 800, ms, turn) for ms, turn in historical]
    link = Mock()
    link.run_request.side_effect = [(previous, snapshot(0))] + [(expected, bytes(15))] * 13
    assert run.preload_start(link, route, None) == expected
    calls = [call.args for call in link.run_request.call_args_list]
    assert calls == [(1, 0), *((2, expected, i, data) for i, data in enumerate(route)),
                     (3, expected, 12, bytes.fromhex("75428c80"))]


@pytest.mark.parametrize("life,partial,size,expected,error", [
    (None, 0, 0, "START 已受理", False),
    (run.PREPARING, 0, 0, "预检中", False),
    (run.RUNNING, 0, 0, "正在执行", False),
    (run.READY, 0, 64, "完整记录", False),
    (run.READY, 1, 0, "部分记录", True),
    (run.READY, 1, 64, "部分记录", True),
    (run.STAGED, 0, 0, "STAGED", True),
    (run.FAULT, 0, 0, "FAULT", True),
])
def test_preload_start_outcome(life: int | None, partial: int, size: int, expected: str, error: bool,
                               capsys: pytest.CaptureFixture[str]) -> None:
    """区分命令受理、预检、运行和记录就绪；部分记录必须报错并给出该轮下载命令。"""
    link = Mock()
    responses = [(7, snapshot(run.STAGED)), (7, bytes(15))]
    if life is None:
        responses.append((7, bytes(15)))
    else:
        responses.extend([TimeoutError(), (7, struct.pack("<BBIIB4x", life, partial, size, 0, 1))])
    link.run_request.side_effect = responses
    route = [struct.pack("<hhHh", 0, 0, 50, 0)]
    if error:
        with pytest.raises(run.RunError) as exc:
            run.preload_start(link, route, 7)
        message = str(exc.value)
    else:
        assert run.preload_start(link, route, 7) == 7
        message = capsys.readouterr().out
    assert expected in message and "已确认启动" not in message
    if life == run.READY:
        assert f"{size} 字节" in message and "--download-run DIR --run-id 0x00000007" in message


def test_existing_partial_log_before_staging() -> None:
    """首次 STATUS 已有部分记录时，提示取回原轮并保留现场。"""
    link = Mock()
    link.run_request.return_value = 7, snapshot(run.READY, size=0)
    with pytest.raises(run.RunError, match="部分记录.*0 字节.*--download-run DIR --run-id 0x00000007"):
        run.preload_start(link, [], None)
    link.run_request.assert_called_once_with(run.STATUS, 0)


@pytest.mark.parametrize("resume", [False, True])
def test_field5_cli_uses_firmware_plan(resume: bool, monkeypatch: pytest.MonkeyPatch) -> None:
    """完整 CLI 只查询、选择内置 v1、按返回的步数和 CRC 显式 START。"""
    link = Mock()
    link.counts = {}
    link.rx.stats.good_frames = link.rx.stats.lost_frames = 0
    monkeypatch.setattr(run.time, "time", lambda: 10)
    monkeypatch.setattr(term, "open_port", Mock())
    monkeypatch.setattr(term, "Link", Mock(return_value=link))
    args = ["term", "--port", "fake", "--start-field5"]
    monkeypatch.setattr(sys, "argv", args + (["--run-id", "77"] if resume else []))
    term.main()
    calls = [call.args for call in link.run_request.call_args_list]
    assert calls == [(8, 77 if resume else 10)]


@pytest.mark.parametrize("reply", [TimeoutError(), run.Rejected(7, 77, 2),
                                   (77, bytes(15)), (77, bytes([65]) + bytes(14))])
def test_field5_requires_valid_plan_reply(reply: object) -> None:
    """选择内置路线失败或步数越界时，不得发 START 或 STOP。"""
    link = Mock()
    link.run_request.side_effect = [(77, snapshot(run.STAGED)), reply]
    with pytest.raises((TimeoutError, run.RunError)):
        run.start_field5(link, 77)
    assert [call.args for call in link.run_request.call_args_list] == [(1, 0), (7, 77, 1)]


@pytest.mark.parametrize("life", [run.PREPARING, run.RUNNING, run.READY, run.FAULT])
def test_field5_reconnect_does_not_restart(life: int) -> None:
    """上次 START 可能已执行；重连查询相同轮号时禁止重选和重启。"""
    link = Mock()
    link.run_request.return_value = 77, snapshot(life)
    with pytest.raises(run.RunError):
        run.start_field5(link, 77)
    link.run_request.assert_called_once_with(1, 0)


def test_watermark_exhausted() -> None:
    """最大轮号不回绕到零。"""
    link = Mock()
    link.run_request.return_value = (0xffffffff, snapshot(0))
    with pytest.raises(run.RunError, match="uint32"):
        run.preload_start(link, [], None)
    link.run_request.assert_called_once_with(1, 0)


@pytest.mark.parametrize("bad", [
    [{"wheels": [0, 0, 1], "turn_cdeg": 10}], [{"wheels": [100, 101, 1], "turn_cdeg": -1}],
    [{"wheels": [True, 100, 5]}], [{"wheels": [801, 800, 1]}], [{"wheels": [0, 0, 65536]}],
    [{"wheels": [0, 0, 0]}], [{"wheels": [100, 100, 1], "turn_cdeg": 18001}],
    [{"wheels": [800, 800, 60001]}] * 2, [{"wheels": [0, 0, 1]}] * 65,
])
def test_invalid_route_before_open(tmp_path: Path, bad: list, monkeypatch: pytest.MonkeyPatch) -> None:
    """非法最后一步不能触发打开串口或下发前面步骤。"""
    path = tmp_path / "route.json"
    path.write_text(json.dumps([{"wheels": [0, 0, 1]}, *bad]))
    monkeypatch.setattr(sys, "argv", ["cli", "--preload-start", str(path), "--port", "fake"])
    monkeypatch.setattr(term, "open_port", lambda *_: pytest.fail("串口不应打开"))
    with pytest.raises(SystemExit):
        term.main()


def test_wait_and_total_limit(tmp_path: Path) -> None:
    """等待段编码四字段，允许总时长恰为两分钟及反向等占空比转角。"""
    route = tmp_path / "path.json"
    route.write_text('[{"wheels":[0,0,65535]},{"wheels":[-800,-800,54465],"turn_cdeg":-18000}]')
    assert run.load_route(route) == [struct.pack("<hhHh", 0, 0, 65535, 0),
                                     struct.pack("<hhHh", -800, -800, 54465, -18000)]


def test_resume_stage_and_disconnect() -> None:
    """恢复时从索引零核对旧步骤；断链不发 START 或 STOP。"""
    link = Mock()
    data = struct.pack("<hhHh", 0, 0, 1000, 0)
    link.run_request.side_effect = [(12, snapshot(1, count=1)), (12, bytes(15)), OSError("断链")]
    with pytest.raises(OSError):
        run.preload_start(link, [data, data], 12)
    assert [c.args for c in link.run_request.call_args_list] == [(1, 0), (2, 12, 0, data), (2, 12, 1, data)]


class Store:
    """模拟一轮就绪日志，允许在某个读取偏移断链并观察 COMMIT 当下的本地原件。"""

    def __init__(self, directory: Path) -> None:
        self.directory = directory
        self.data = bytes(range(256)) * 4
        self.crc = zlib.crc32(self.data)
        self.cut: int | None = None
        self.offsets: list[int] = []
        self.commits = 0
        self.deleted = False

    def run_request(self, op: int, rid: int, arg: int = 0, body: bytes = b"") -> tuple[int, bytes]:
        """STATUS 返回本轮，READ 返回 11 字节，COMMIT 模拟已删除但 ACK 丢失。"""
        if op == 1:
            assert rid == 0
            return 7, snapshot(0 if self.deleted else 4, len(self.data), self.crc)
        assert rid == 7
        if op == 4:
            self.offsets.append(arg)
            if arg == self.cut:
                raise OSError("断链")
            return rid, struct.pack("<I11s", arg, self.data[arg:arg + 11])
        assert op == 5 and arg == len(self.data) and body == struct.pack("<I", self.crc)
        assert (self.directory / "run-00000007.bin").read_bytes() == self.data
        assert (self.directory / "run-00000007.receipt").stat().st_size > 0
        self.commits += 1
        self.deleted = True
        raise TimeoutError("擦除回包丢失")


@pytest.mark.parametrize("cut", [715, 1023])
def test_download_resume_and_commit_ack_loss(tmp_path: Path, cut: int) -> None:
    """反复断连及进程重启后精确续读；1023 偏移处仅剩一字节，其余十字节为填充。"""
    board = Store(tmp_path)
    board.cut = cut
    with pytest.raises(OSError):
        run.download(board, tmp_path, None)
    assert board.commits == 0 and not list(tmp_path.glob("*.bin"))
    part = next(tmp_path.glob("*.part"))
    assert part.read_bytes() == board.data[:cut]
    # 新进程只继承临时文件；首笔就断线也不能损失或重复追加前缀。
    board = Store(tmp_path)
    board.cut = cut
    with pytest.raises(OSError):
        run.download(board, tmp_path, 7)
    assert board.offsets == [cut] and board.commits == 0
    assert part.read_bytes() == board.data[:cut]
    board = Store(tmp_path)
    saved = run.download(board, tmp_path, 7)
    assert board.offsets == list(range(cut, len(board.data), 11))
    assert saved.read_bytes() == board.data
    assert run.download(board, tmp_path, 7) == saved and board.commits == 1


@pytest.mark.parametrize("persistent", [False, True])
def test_download_retries_only_timed_out_offset(tmp_path: Path, persistent: bool, monkeypatch: pytest.MonkeyPatch) -> None:
    """在第二批倒数第一笔耗尽链路重发，已收字节不得重读或重复入盘。"""
    board = Store(tmp_path)
    board.data *= 2
    board.crc = zlib.crc32(board.data)
    at = 127 * 11
    calls = []
    link = Mock()
    synced_sizes = []
    fsync = run.os.fsync

    def sync(fd: int) -> None:
        """记录真正 fsync 时的文件长度，区分持久断点与仅在关闭时刷出的缓冲数据。"""
        fsync(fd)
        synced_sizes.append(run.os.fstat(fd).st_size)

    monkeypatch.setattr(run.os, "fsync", sync)

    def request(op: int, rid: int, *fields: int) -> tuple[int, bytes]:
        """对指定偏移模拟一次或持续超时；其他操作交给校验本地原件的存储替身。"""
        if op == run.READ:
            calls.append(fields[0])
            if fields[0] == at and (persistent or calls.count(at) == 1):
                raise TimeoutError("READ 超时")
        return board.run_request(op, rid, *fields)

    link.run_request.side_effect = request
    if persistent:
        with pytest.raises(TimeoutError):
            run.download(link, tmp_path, 7)
        assert calls == [*range(0, at, 11), at, at]
        assert board.commits == 0 and not list(tmp_path.glob("*.bin"))
        assert next(tmp_path.glob("*.part")).read_bytes() == board.data[:at]
        assert at in synced_sizes
        saved = run.download(board, tmp_path, 7)
        assert board.offsets == list(range(0, len(board.data), 11))
        assert saved.read_bytes() == board.data and board.commits == 1
    else:
        saved = run.download(link, tmp_path, 7)
        assert saved.read_bytes() == board.data and board.commits == 1
        assert calls == [*range(0, at, 11), at, *range(at, len(board.data), 11)]


@pytest.mark.parametrize("end,first", [(704, 704), (718, 715), (1023, 1023), (1024, None)])
def test_restart_from_partial_file(tmp_path: Path, end: int, first: int | None) -> None:
    """恢复旧整批、撕裂分块、短尾及已完整未发布的文件。"""
    board = Store(tmp_path)
    part = tmp_path / f"run-00000007.{len(board.data)}.{board.crc:08x}.part"
    prefix = board.data[:end] if end != 718 else board.data[:715] + b"bad"
    part.write_bytes(prefix)
    saved = run.download(board, tmp_path, 7)
    assert board.offsets == ([] if first is None else list(range(first, len(board.data), 11)))
    assert saved.read_bytes() == board.data and board.commits == 1


def test_corrupt_checkpoint_cannot_commit(tmp_path: Path) -> None:
    """偏移对齐不能证明前缀正确；整轮 CRC 不符必须拒绝发布和删除。"""
    board = Store(tmp_path)
    part = tmp_path / f"run-00000007.{len(board.data)}.{board.crc:08x}.part"
    part.write_bytes(b"X" + board.data[1:715])
    with pytest.raises(run.RunError, match="CRC32"):
        run.download(board, tmp_path, 7)
    assert board.offsets[0] == 715
    assert not list(tmp_path.glob("*.bin")) and board.commits == 0 and part.stat().st_size == 0


@pytest.mark.parametrize("bad_body", [struct.pack("<I11s", 0, b"wrong"), struct.pack("<I", 11)])
def test_checkpoint_excludes_invalid_reply(tmp_path: Path, bad_body: bytes) -> None:
    """错误偏移或缺少数据的应答不能推进断点，也不能耗尽预算后被当成空块。"""
    board = Store(tmp_path)
    link = Mock()
    link.run_request.side_effect = [(7, snapshot(run.READY, len(board.data), board.crc)),
                                   (7, struct.pack("<I11s", 0, board.data[:11])), (7, bad_body)]
    with pytest.raises(run.RunError, match="READ"):
        run.download(link, tmp_path, 7)
    assert next(tmp_path.glob("*.part")).read_bytes() == board.data[:11]
    assert [call.args for call in link.run_request.call_args_list] == [(1, 0), (4, 7, 0), (4, 7, 11)]


@pytest.mark.parametrize("failure", ["crc", "conflict", "fsync", "publish"])
def test_no_commit_on_file_failure(tmp_path: Path, failure: str, monkeypatch: pytest.MonkeyPatch) -> None:
    """校验、写盘或发布失败必须保留车端原件及同名旧轮。"""
    board = Store(tmp_path)
    dest = tmp_path / "run-00000007.bin"
    if failure == "crc":
        board.crc ^= 1
    elif failure == "conflict":
        dest.write_bytes(b"old")
    elif failure == "fsync":
        monkeypatch.setattr(run.os, "fsync", Mock(side_effect=OSError("disk")))
    else:
        monkeypatch.setattr(run, "_publish", Mock(side_effect=OSError("publish")))
    with pytest.raises((OSError, run.RunError)):
        run.download(board, tmp_path, 7)
    assert board.commits == 0
    if failure == "conflict":
        assert dest.read_bytes() == b"old"


@pytest.mark.parametrize("watermark,life,ok", [(7, 0, True), (8, 0, True), (6, 0, False), (8, 4, False)])
def test_erase_status_busy_then_watermark(watermark: int, life: int, ok: bool, monkeypatch: pytest.MonkeyPatch) -> None:
    """模拟六十秒擦除，BUSY 后只有 EMPTY 且高水位足够才确认成功。"""
    clock = [0.]
    monkeypatch.setattr(run.time, "monotonic", lambda: clock[0])
    monkeypatch.setattr(run.time, "sleep", lambda s: clock.__setitem__(0, clock[0] + s))
    link = Mock()
    link.run_request.side_effect = [TimeoutError(), *([run.Rejected(1, 0, 1)] * 120), (watermark, snapshot(life))]
    if ok:
        run._commit(link, 7, 64, 123)
    else:
        with pytest.raises(run.RunError):
            run._commit(link, 7, 64, 123)
    assert clock[0] == 60
    assert all(call.args == (1, 0) for call in link.run_request.call_args_list[1:])


def test_completed_trigger_reply_survives_late_busy(monkeypatch: pytest.MonkeyPatch) -> None:
    """同一 op/tag/轮号的 BUSY 在完成前后抵达，最终确认保持成功。"""
    monkeypatch.setattr(term.threading.Thread, "start", lambda _: None)
    link = term.Link(Mock())
    link.run_pending = (8, 7, 42)
    with link.run_cond:
        for status in (1, 0, 1):
            link._on_frame(term.nm.RUN_RESPONSE, 0,
                           term.nm.pack(term.nm.RUN_RESPONSE, 8, 7, 42, status, *bytes(15)))
    assert link.run_reply[:4] == (8, 7, 42, 0)


@pytest.mark.parametrize("op", range(1, 8))
def test_legacy_route_cannot_write_serial(op: int, monkeypatch: pytest.MonkeyPatch) -> None:
    """先前 STATUS/STEP/START/READ/COMMIT/STOP/FIELD_PLAN 全部拒绝。"""
    monkeypatch.setattr(term.threading.Thread, "start", lambda _: None)
    radio = Mock()
    link = term.Link(radio)
    with pytest.raises(ValueError):
        link.run_request(op, 7)
    radio.write.assert_not_called()


@pytest.mark.parametrize("operation", [8, 9])
def test_real_link_matches_reply_and_retries(operation: int, monkeypatch: pytest.MonkeyPatch) -> None:
    """以真实帧层和 Link 线程拒绝错误 op/tag/id/offset，补发时保留整笔请求。"""
    inbound: Queue[bytes] = Queue()
    payloads: list[bytes] = []
    class Radio:
        in_waiting = 0

        def read(self, size: int) -> bytes:
            try:
                return inbound.get(timeout=.005)
            except Empty:
                return b""

        def write(self, wire: bytes) -> None:
            def receive(mid: int, seq: int, data: bytes) -> None:
                assert mid == 0x28 and len(wire) == 31
                payloads.append(data)
                op, tag, rid, offset, pad = struct.unpack("<BBII12s", data)
                assert (op, rid, offset, pad) == (operation, 7, 0, bytes(12))
                cases = [(17 - operation, tag, rid, 0), (operation, tag ^ 1, rid, 0), (operation, tag, 6, 0)]
                if len(payloads) > 1:
                    cases = [(operation, tag, rid, 0)]
                for a, b, c, d in cases:
                    reply = struct.pack("<BBIBI11s", a, b, c, 0, d, b"abcdefghijk")
                    inbound.put(term.encode_frame(0x1C, seq, reply))
            term.FrameRx().feed(wire, receive)
    monkeypatch.setattr(term, "REPLY_WAIT_S", .035)
    link = term.Link(Radio())
    try:
        assert link.run_request(operation, 7) == (7, struct.pack("<I", 0) + b"abcdefghijk")
    finally:
        link.close()
    assert len(payloads) == 2 and payloads[0] == payloads[1]


@pytest.mark.parametrize("args", [["--start-field5"], ["--download-run", "."], ["--preload-start", "missing.json"],
                                  ["--stop-run", "7"], ["--decode-run", "missing.bin"]])
def test_all_excludes_active_operations(args: list[str], monkeypatch: pytest.MonkeyPatch) -> None:
    """混用 --all 时在打开端口前拒绝所有主动操作。"""
    monkeypatch.setattr(sys, "argv", ["term", "--port", "fake", "--all", *args])
    monkeypatch.setattr(term, "open_port", lambda *_: pytest.fail("被动监听参数冲突"))
    with pytest.raises(SystemExit) as error:
        term.main()
    assert error.value.code == 2


def test_stop_staged_cli(monkeypatch: pytest.MonkeyPatch) -> None:
    """命令行显式指定暂存轮号，终端只向该轮发送 STOP。"""
    link = Mock()
    link.counts = {}
    link.rx.stats.good_frames = link.rx.stats.lost_frames = 0
    monkeypatch.setattr(term, "open_port", Mock())
    monkeypatch.setattr(term, "Link", Mock(return_value=link))
    monkeypatch.setattr(sys, "argv", ["term", "--port", "fake", "--stop-run", "0x1234"])
    term.main()
    link.run_request.assert_called_once_with(9, 0x1234)


def test_resume_after_commit_io_failure(tmp_path: Path) -> None:
    """车端明确报 IO 时保留已发布原件；重连重新校验该文件后只重发 COMMIT。"""
    board = Store(tmp_path)
    session = Mock()
    def reject_commit(op: int, *args: object) -> tuple[int, bytes]:
        """仅在车端删除阶段注入错误。"""
        if op == run.COMMIT:
            raise run.Rejected(op, 7, 4)
        return board.run_request(op, *args)
    session.run_request.side_effect = reject_commit
    with pytest.raises(run.Rejected, match="IO"):
        run.download(session, tmp_path, None)
    assert (tmp_path / "run-00000007.bin").read_bytes() == board.data
    board.offsets.clear()
    run.download(board, tmp_path, 7)
    assert not board.offsets and board.commits == 1


def test_offline_csv(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """从原件解码有符号数据和标志；CSV 已存在或样本截断时不覆盖旧结果。"""
    src = tmp_path / "run.bin"
    sample = struct.pack("<IBBHiiIhhiI3i3i4h", 123, 4, 13, 1, -100, 101, 9, -33, 90, -800,
                         77, -1, 2, -3, 4, -5, 6, 800, 800, 777, 798)
    src.write_bytes(sample)
    monkeypatch.setattr(sys, "argv", ["cli", "--decode-run", str(src)])
    monkeypatch.setattr(term, "open_port", lambda *_: pytest.fail("离线解码不应开串口"))
    term.main()
    row, = csv.DictReader(src.with_suffix(".csv").read_text().splitlines())
    assert [row[k] for k in ("encA", "wz_mdps", "acc_z", "actual_r", "hwt_fresh", "bmi_valid", "straight", "final")] == [
        "-100", "-800", "-3", "798", "1", "0", "1", "1"]
    with pytest.raises(FileExistsError):
        run.decode_csv(src)
    assert src.read_bytes() == sample
    src.write_bytes(sample[:-1])
    with pytest.raises(run.RunError):
        run.decode_csv(src)
