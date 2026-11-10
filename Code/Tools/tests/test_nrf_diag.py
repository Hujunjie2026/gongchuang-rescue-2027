"""无线诊断的可观察行为：不混帧、标识缺行、展示新样本。"""

from __future__ import annotations

import sys
import threading
from queue import Empty, Queue
from pathlib import Path
from types import SimpleNamespace

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import nrf_diag as diag
import nrf_msg as nm
from nrf_diag import RowReceiver


def test_partial_frame_is_not_combined_with_next_and_reordered_rows_are_safe() -> None:
    """第一帧少一行；第二帧的八行按逆序到达，且有一次重复。"""
    rx = RowReceiver()
    for row in range(7):
        assert rx.feed(20, row, (100,) * 8, 1.0) is None
    assert rx.feed(21, 7, (7,) * 8, 1.1) is None
    assert rx.feed(21, 7, (7,) * 8, 1.1) is None
    assert rx.feed(20, 7, (100,) * 8, 1.1) is None
    for row in range(6, 0, -1):
        assert rx.feed(21, row, (row,) * 8, 1.1) is None
    assert rx.feed(21, 0, (0,) * 8, 1.1) == tuple((i,) * 8 for i in range(8))
    assert (rx.complete, rx.partial, rx.missing_rows, rx.duplicate, rx.late) == (1, 1, 1, 1, 1)


def test_timeout_and_wrap_do_not_resurrect_old_frame() -> None:
    """超时前后的行不再拼接；帧号回绕后的 0 是新帧，不是迟到帧。"""
    rx = RowReceiver()
    rx.feed(0xFFFFFFFF, 0, (123,) * 8, 1)
    rx.expire(2)
    for i in range(1, 8):
        rx.feed(0xFFFFFFFF, i, (123,) * 8, 2)
    for i in range(8):
        rx.feed(0, i, (124,) * 8, 2.01)
    assert (rx.complete, rx.partial, rx.missing_rows) == (1, 1, 7)


def test_reset_discards_partial_and_duplicate_imu_is_not_a_new_sample() -> None:
    """按主控启动时间识别复位，两个启动周期里相同帧号和 IMU 时间戳不能混算。"""
    from nrf_diag import Diagnostics
    import nrf_msg as nm

    d = Diagnostics()
    d.feed(nm.TLM_STATE, (1500, 0), 0.0)
    for i in range(7):
        d.feed(nm.TLM_TOF_ROW, (1, i, *([21] * 8)), 0.1)
    d.feed(nm.TLM_IMU, (10000, 0, 0, 1000, 0, 0, 0), 0.1)
    d.feed(nm.TLM_IMU, (10000, 0, 0, 1000, 0, 0, 0), 0.2)
    assert d.fresh[nm.TLM_IMU] == 1
    d.feed(nm.TLM_STATE, (30, 0), 0.3)
    d.feed(nm.TLM_TOF_ROW, (1, 7, *([99] * 8)), 0.31)
    assert d.resets == 1 and d.grid is None and d.tof.partial == 1


def test_lost_capability_reply_is_not_reported_as_legacy_firmware() -> None:
    """相同的无应答在比赛模式是预期行为，在调试模式是链路/能力未确认。"""
    from nrf_diag import capability_issue

    assert capability_issue(1, None) == "match mode"
    assert capability_issue(0, None) == "no capability reply; link or firmware unconfirmed"
    assert capability_issue(0, (99, 0xF0, 1, 0)) == "legacy firmware (unknown capability parameter)"
    assert capability_issue(0, (99, 0xF0, 0, 4)) is None


class Board:
    """虚拟收发边界：启停、应答、新状态、编码器和点阵行；使用确定性时钟验证租期。"""

    def __init__(self) -> None:
        """状态起始 tx_fail=65535；测量中的第一条状态延迟 0.35 s 并回绕至 0。"""
        self.clock = 0.0
        self.lock = threading.Lock()
        self.latest = {nm.TLM_STATE: (0,) * 6 + (65535, 0, 0, 0)}
        self.rx = SimpleNamespace(stats=SimpleNamespace(good_frames=0, lost_frames=0, crc_errors=0))
        self.rx_bytes = 0
        self.pongs: dict[int, int] = {}
        self.diagnostics: diag.Diagnostics | None = None
        self.calls: list[tuple[int, ...]] = []
        self.profile = 0
        self.next_row = 0

    def monotonic(self) -> float:
        """返回虚拟秒。"""
        return self.clock

    def perf_counter_ns(self) -> int:
        """返回虚拟纳秒，供只读 PING 使用。"""
        return int(self.clock * 1e9)

    def sleep(self, seconds: float) -> None:
        """等待期间产生测试所需的状态、编码器及慢速快照。"""
        self.clock += seconds
        if not self.diagnostics:
            return
        if self.clock >= 0.35:
            state = (int(self.clock * 1000),) + (0,) * 9
            self.latest[nm.TLM_STATE] = state
            self.diagnostics.feed(nm.TLM_STATE, state, self.clock)
        self.diagnostics.feed(nm.TLM_ENCODER, (int(self.clock * 1e6), 0, 0), self.clock)
        # 头尾行相隔约 1.75 秒：连续流的 0.75 秒 TTL 不适用于 3 秒租期的单张快照。
        if self.profile == 4 and self.next_row < 8 and self.clock >= 0.25 * self.next_row:
            self.diagnostics.feed(nm.TLM_TOF_ROW, (90, self.next_row, *((421,) * 8)), self.clock)
            self.next_row += 1

    def send_cmd(self, mid: int, *fields: int) -> tuple[bool, int, tuple[int, ...]]:
        """记录命令并返回能力版本或对应诊断确认。"""
        self.calls.append((mid, *fields))
        if mid == nm.DIAG_SUB:
            self.profile = fields[1]
        return True, 1, (1, fields[0], 0, 4) if mid == nm.PARAM_GET else (1, mid, 0)

    def send(self, mid: int, seq: int, stamp_us: int) -> None:
        """基准只发 PING，模拟 1234 µs 的回程。"""
        assert mid == nm.PING
        self.pongs[seq] = 1234


@pytest.fixture
def board(monkeypatch: pytest.MonkeyPatch) -> Board:
    """让 PC 代码使用虚拟收发边界与虚拟秒，离线测试不尝试打开串口。"""
    simulated = Board()
    monkeypatch.setattr(diag, "time", simulated)
    return simulated


def test_client_renews_a_live_subscription_and_stops_on_exit(board: Board,
                                                            capsys: pytest.CaptureFixture[str]) -> None:
    """持续 4 秒应首订、两次续租、退出停订；首个状态间隔和计数回绕需正确报告。"""
    assert diag.run_diagnostics(board, "mid", 4, 4)
    assert board.calls == [(nm.PARAM_GET, 0xF0), (nm.DIAG_SUB, 0, 0),
                           *((nm.DIAG_SUB, 4, 2),) * 3, (nm.DIAG_SUB, 0, 0)]
    output = capsys.readouterr().out
    assert "car_tx_fail_delta=1" in output and "state_max_gap_ms=350" in output


def test_snapshot_accepts_tail_inside_single_lease(board: Board, capsys: pytest.CaptureFixture[str]) -> None:
    """慢速单张仍输出八行，只发一次抓取；等待不会扩展到第二个 3 秒租期。"""
    assert diag.run_diagnostics(board, "snapshot", 2, 10)
    assert 1.7 < board.clock < 3.2
    assert board.calls.count((nm.DIAG_SUB, 2, 4)) == 1
    assert board.calls[-1] == (nm.DIAG_SUB, 0, 0)
    assert "tof complete=1 partial=0" in capsys.readouterr().out


def test_bench_compares_all_profiles_when_one_stream_is_offline(board: Board,
                                                              capsys: pytest.CaptureFixture[str]) -> None:
    """无线健康但 IMU 缺样本时，其他档仍可测；结果保留缺样本，不宣称通过。"""
    assert not diag.run_diagnostics(board, "bench", 5, 1)
    for profile in (1, 2, 3):
        assert (nm.DIAG_SUB, 5, profile) in board.calls
    output = capsys.readouterr().out
    assert output.count("rtt_p95_us=1234") == 3
    assert output.count("diag_cmd sent=2 confirmed=2 first_try_ok=2 attempts_total=2 failed=0") == 3
    assert output.count("no new requested samples: imu") == 3
    assert "not a full-load capacity test" in output


def test_bench_reports_delivery_even_after_failed_renewal(board: Board, monkeypatch: pytest.MonkeyPatch,
                                                          capsys: pytest.CaptureFixture[str]) -> None:
    """首订三次发送才确认、续租六次仍未确认、停订首发确认；都计入第一档，不另发测试命令。"""
    send = board.send_cmd
    requests = 0

    def lose_reply(mid: int, *fields: int) -> tuple[bool, int, tuple[int, ...] | None]:
        """只干扰非零档位，起始探测/清租不属于任何档的命令样本。"""
        nonlocal requests
        ok, attempts, reply = send(mid, *fields)
        if mid == nm.DIAG_SUB and fields[1]:
            requests += 1
            return (True, 3, reply) if requests == 1 else (False, 6, None)
        return ok, attempts, reply

    monkeypatch.setattr(board, "send_cmd", lose_reply)
    assert not diag.run_diagnostics(board, "bench", 4, 4)
    assert board.calls == [(nm.PARAM_GET, 0xF0), (nm.DIAG_SUB, 0, 0), (nm.DIAG_SUB, 4, 1),
                           (nm.DIAG_SUB, 4, 1), (nm.DIAG_SUB, 0, 0)]
    assert "profile=low diag_cmd sent=3 confirmed=2 first_try_ok=1 attempts_total=10 failed=1" in capsys.readouterr().out


@pytest.mark.parametrize("cmd,fields", [(nm.DIAG_SUB, (2, 4)), (nm.PARAM_GET, (0xF0,))])
def test_wrong_referenced_command_or_parameter_cannot_confirm(cmd: int, fields: tuple[int, ...]) -> None:
    """真实帧与后台解析器：同序号、错误命令/参数号不算确认；第二次发送匹配后才返回成功。"""
    from nrf_term import FrameRx, Link, encode_frame

    class Radio:
        """仅为本次收发提供字节通道：第一次回同序号的错误引用，第二次回正确引用。"""

        in_waiting = 0

        def __init__(self) -> None:
            """队列模拟串口驱动的读超时；无需硬件或等待整个命令重试窗口。"""
            self.inbound: Queue[bytes] = Queue()
            self.calls = 0

        def read(self, size: int) -> bytes:
            """向后台交付已经编码的应答帧；短暂超时使 Link.close 能结束循环。"""
            try:
                return self.inbound.get(timeout=0.01)
            except Empty:
                return b""

        def write(self, wire: bytes) -> None:
            """验证 PC 发出的命令并以相应序号构造应答。"""
            def respond(mid: int, seq: int, payload: bytes) -> None:
                """修改首个应答的引用域，CRC、类型与命令序号仍合法。"""
                cmd_seq = nm.unpack(mid, payload)[0]
                self.calls += 1
                ref = (mid if mid == nm.DIAG_SUB else fields[0]) + int(self.calls == 1)
                reply = (cmd_seq, ref, 0) if mid == nm.DIAG_SUB else (cmd_seq, ref, 0, 4)
                ack_id = nm.REPLY_OF[mid]
                self.inbound.put(encode_frame(ack_id, seq, nm.pack(ack_id, *reply)))

            FrameRx().feed(wire, respond)

    radio = Radio()
    link = Link(radio)
    try:
        success, attempts, _ = link.send_cmd(cmd, *fields)
        assert success and attempts == radio.calls == 2
    finally:
        link.close()
