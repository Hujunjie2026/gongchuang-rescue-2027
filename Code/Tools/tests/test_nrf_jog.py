"""无线短程点动的 PC 串口与遥测验收边界，见 nrf-link.md。"""
import re
import sys
import time
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import nrf_msg as nm
import nrf_term as term


def test_lost_jog_ack_never_retransmits() -> None:
    """让 USB 收发器始终没有 ACK，捕获实际写出的带动力指令帧数。"""
    class SilentRadio:
        """离线串口边界，时间单位秒。"""
        in_waiting = 0
        writes = 0

        def read(self, size: int) -> bytes:
            """模拟串口等待，返回零字节。"""
            time.sleep(.001)
            return b""

        def write(self, data: bytes) -> int:
            """记录完整帧写入并返回其字节数。"""
            self.writes += 1
            return len(data)

    radio = SilentRadio()
    link = term.Link(radio)
    try:
        assert link.send_cmd(nm.CMD_WHEELS, -100, 100, 200) == (False, 1, None)
        assert radio.writes == 1
    finally:
        link.close()


@pytest.mark.parametrize("mid,fields", [(nm.CMD_KEEP, (1337,)), (nm.DIAG_SUB, (6, 2))])
def test_retry_preserves_sequence_and_hard_deadline(mid: int, fields: tuple[int, ...],
                                                    monkeypatch: pytest.MonkeyPatch) -> None:
    """模拟超时及退避，以真实发送接口验证重试保持原序号，达到截止点后不会写出。"""
    import threading
    from types import SimpleNamespace
    clock = SimpleNamespace(now=10.0)
    def advance(seconds: float) -> None:
        """模拟等待指定秒数。"""
        clock.now += seconds
    monkeypatch.setattr(term, "time", SimpleNamespace(monotonic=lambda: clock.now, sleep=advance))
    link = object.__new__(term.Link)
    link.lock = threading.Lock()
    link.acks = {}
    link.ack_event = SimpleNamespace(clear=lambda: None, wait=advance)
    link.cmd_seq = 65535
    link.monitor_debug_only = False
    writes = []
    def send(mid: int, seq: int, *fields: int) -> None:
        """记录写出的逻辑序号、字段和截止点之前的时刻。"""
        writes.append((clock.now, mid, seq, fields))
    monkeypatch.setattr(link, "send", send)
    deadline = clock.now + .210
    assert link.send_cmd(mid, *fields, deadline=deadline) == (False, 3, None)
    assert len(writes) == 3 and all(w[0] < deadline and w[1:] == (mid, 65535, fields) for w in writes)
    assert clock.now <= deadline and link.cmd_seq == 0
    writes.clear()
    assert link.send_cmd(mid, *fields, deadline=clock.now) == (False, 0, None)
    assert not writes
    def confirm_second(mid: int, seq: int, *args: int) -> None:
        """首发 ACK 丢失，再次发送后收到主控缓存的确认。"""
        send(mid, seq, *args)
        if len(writes) == 2:
            link.acks[seq] = (nm.CMD_ACK, (seq, mid, 0))
    monkeypatch.setattr(link, "send", confirm_second)
    assert link.send_cmd(mid, *fields, deadline=clock.now + .22) == (True, 2, (1, mid, 0))
    assert len(writes) == 2 and writes[0][1:] == writes[1][1:]


@pytest.mark.parametrize("streams,mask,missing", [
    (None, 6, "TLM_TOF_ROW"), (frozenset({"enc", "imu"}), 5, "TLM_IMU"),
    (frozenset({"enc", "hwt101"}), 4, "TLM_HWT101")])
def test_missing_sensor_prevents_movement(monkeypatch: pytest.MonkeyPatch, streams: frozenset[str] | None,
                                         mask: int, missing: str, capsys: pytest.CaptureFixture[str]) -> None:
    """车仅上报编码器和状态，缺任一要求的传感器时不发动作，HWT 广播不占订阅位。"""
    from test_nrf_diag import Board
    import nrf_jog as jog
    class NoGrid(Board):
        """支持轮控制协议版本 1，传感器边界保留编码器采样。"""
        def send_cmd(self, mid: int, *fields: int) -> tuple[bool, int, tuple[int, ...]]:
            """为 0xF1 返回能力 1，其余沿用基类的诊断响应。"""
            if mid == nm.PARAM_GET:
                self.calls.append((mid, *fields))
                return True, 1, (77, fields[0], 0, 1)
            return super().send_cmd(mid, *fields)
    board = NoGrid()
    monkeypatch.setattr(jog, "time", board)
    options = {"require_streams": streams} if streams is not None else {}
    assert not jog.run_wheels(board, 100, 100, 250, **options)
    assert all(call[0] != nm.CMD_WHEELS for call in board.calls)
    assert (nm.DIAG_SUB, mask, 2) in board.calls
    assert missing in capsys.readouterr().out


@pytest.mark.parametrize("failure,duration_ms", [("", 250), ("tail", 250), ("", 3000), ("renew", 3000),
                                                ("match", 3000), ("start_ack", 3000), ("keep_ack", 3000),
                                                ("late", 3000), ("old", 3000), ("inertial", 3000),
                                                ("hwt_stale", 3000), ("hwt_frozen_baseline", 3000),
                                                ("unused_renew", 650), ("delayed_sub_ack", 1750)])
def test_movement_and_stop_require_fresh_tail(monkeypatch: pytest.MonkeyPatch, failure: str, duration_ms: int,
                                             capsys: pytest.CaptureFixture[str]) -> None:
    """实际运动后独立验证静止；末尾失联不能沿用已收过的静止值宣布成功。"""
    from test_nrf_diag import Board
    import nrf_jog as jog

    class TrackBoard(Board):
        """确定性无线边界，模拟右轮计数增、左轮减和 5 Hz 的同帧点阵。"""
        tick = 0
        cmd_seq = 40
        original_seq = -1
        moved_at: float | None = None
        lease_end = 0.0

        def sleep(self, seconds: float) -> None:
            """以 50 ms 的状态、100 ms 的编码器节拍和 200 ms 的点阵节拍推进虚拟时间。"""
            delay = .55 if failure == "late" and self.moved_at == self.clock else 0
            deadline = self.clock + seconds + delay
            while (self.tick + 1) / 20 <= deadline:
                self.tick += 1
                at = self.tick / 20
                if failure == "tail" and self.moved_at is not None and at > self.moved_at + .65:
                    continue
                mode = int(failure == "match" and self.moved_at is not None and at > self.moved_at + .5)
                state = (self.tick * 50, mode) + (0,) * 8
                self.diagnostics.feed(nm.TLM_STATE, state, at)
                if not self.profile or at >= self.lease_end:
                    continue
                if self.tick % 2 == 0:
                    after = 0 if self.moved_at is None else at - self.moved_at
                    count = int(min(duration_ms / 1000, max(0, after)) * 8000)
                    self.diagnostics.feed(nm.TLM_ENCODER, (self.tick * 50000, count, -count), at)
                    # 航向跨过 +180° 到 −180°，实际只向正方向变化 2°；重复时标不能续命。
                    stamp = self.tick * 50
                    if failure == "hwt_stale" and self.moved_at is not None:
                        stamp = int(self.moved_at * 1000)
                    elif failure == "hwt_frozen_baseline":
                        stamp = 1
                    self.diagnostics.feed(nm.TLM_HWT101, (stamp, -17900 if after > 0 else 17900, 0), at)
                    self.diagnostics.feed(nm.TLM_IMU, (self.tick * 50000, 0, 0, 1000, 0, 0, 0), at)
                if self.tick % 4 == 0:
                    for row in range(8):
                        self.diagnostics.feed(nm.TLM_TOF_ROW, (self.tick, row) + (267,) * 8, at)
            self.clock = deadline

        def send_cmd(self, mid: int, *fields: int, deadline: float | None = None) -> tuple[bool, int, tuple[int, ...] | None]:
            """记录运动与保活所用的序号，诊断续租与保活受截止时间约束。"""
            seq = self.cmd_seq
            self.cmd_seq += 1
            if mid == nm.PARAM_GET:
                self.calls.append((mid, *fields))
                return True, 1, (seq, fields[0], int(failure == "old"), 1)
            if mid == nm.CMD_WHEELS:
                self.moved_at = self.clock
                self.original_seq = seq
                if failure == "start_ack":
                    self.calls.append((mid, *fields))
                    return False, 1, None
            if mid == nm.CMD_KEEP:
                assert fields == (self.original_seq,)
                assert self.clock < deadline <= self.moved_at + duration_ms / 1000
                if failure == "keep_ack":
                    self.calls.append((mid, *fields))
                    return False, 1, None
            if mid == nm.DIAG_SUB and fields[0]:
                if self.moved_at is not None:
                    assert self.clock < deadline
                if self.moved_at is not None and failure in ("renew", "unused_renew"):
                    self.calls.append((mid, *fields))
                    return False, 1, None
                self.lease_end = self.clock + 3
                if failure == "delayed_sub_ack" and self.moved_at is None:
                    self.profile = fields[1]
                    self.sleep(.3)
            return super().send_cmd(mid, *fields)

    board = TrackBoard()
    monkeypatch.setattr(jog, "time", board)
    streams = frozenset({"enc", "imu", "hwt101", "tof"}) if failure in ("inertial", "hwt_stale", "hwt_frozen_baseline") else None
    assert jog.run_wheels(board, 100, 100, duration_ms, require_streams=streams) is (
        failure in ("", "inertial", "unused_renew", "delayed_sub_ack"))
    assert board.calls.count((nm.CMD_WHEELS, 100, 100, duration_ms)) == (0 if failure in ("old", "hwt_frozen_baseline") else 1)
    if failure in ("old", "start_ack", "late", "keep_ack"):
        assert sum(c[0] == nm.CMD_KEEP for c in board.calls) == int(failure == "keep_ack")
    if (duration_ms == 3000 and not failure) or failure == "delayed_sub_ack":
        assert board.calls.count((nm.DIAG_SUB, 6, 2)) == 2
    if failure == "unused_renew":
        assert board.calls.count((nm.DIAG_SUB, 6, 2)) == 1
        assert (nm.DIAG_SUB, 0, 0) in board.calls
    if duration_ms < 500:
        assert all(c[0] != nm.CMD_KEEP for c in board.calls)
    if failure in ("renew", "match"):
        assert board.calls.count((nm.DIAG_SUB, 6, 2)) == (2 if failure == "renew" else 1)
    output = capsys.readouterr().out
    if failure == "inertial":
        assert (nm.DIAG_SUB, 7, 2) in board.calls
        assert "yaw_delta_deg=2.00" in output and "acc_mg=(0, 0, 1000)" in output
    elif failure == "hwt_stale":
        assert "stale TLM_HWT101" in output and "yaw_delta_deg=unavailable" in output
        assert sum(call[0] == nm.CMD_KEEP for call in board.calls) < 4
    elif not failure or failure == "tail":
        assert f"delta(A,B)=({duration_ms*8}, {-duration_ms*8})" in output
        assert f"encoder_rest={not failure}" in output
    elif failure == "renew":
        assert "DIAG_SUB ACK timeout" in output
    elif failure == "match":
        assert "MCU entered match mode" in output
    elif failure == "keep_ack":
        assert "CMD_KEEP ACK timeout" in output
    elif failure == "late":
        assert "500 ms keepalive deadline elapsed" in output


@pytest.mark.parametrize("duty,ms", [(301, 100), (50, 65536), (0, 30), (-301, 10), (1, 0)])
def test_invalid_jog_is_rejected_before_opening_port(duty: int, ms: int, monkeypatch: pytest.MonkeyPatch) -> None:
    """越界、反向或半个停车命令均不得访问串口。"""
    monkeypatch.setattr(sys, "argv", ["nrf_term", "--port", "unused", "--jog", str(duty), str(ms)])
    monkeypatch.setattr(term, "open_port", lambda *_: pytest.fail("unexpected serial open"))
    with pytest.raises(SystemExit) as caught:
        term.main()
    assert caught.value.code == 2


@pytest.mark.parametrize("duration_ms,counts", [(1, 2000), (250, 1)])
def test_short_window_or_one_count_does_not_pass(duration_ms: int, counts: int) -> None:
    """短脉冲两端有位移但窗口无数据，或仅左右各抖一个计数，都不能宣称完整验收。"""
    from nrf_jog import JogSamples, _report
    samples = JogSamples()
    for i in range(12):
        at = i / 10
        count = counts if i > 2 else 0
        samples.feed(nm.TLM_STATE, (100*i,) + (0,)*9, at)
        samples.feed(nm.TLM_ENCODER, (100000*i, count, -count), at)
        for row in range(8):
            samples.feed(nm.TLM_TOF_ROW, (i, row) + (367,)*8, at)
    assert not _report(samples, .2, duration_ms, 1.1, 100, 100, True)


@pytest.mark.parametrize("missing", ["enc", "tof", None])
def test_short_motion_with_recovered_tail_gap(missing: str | None,
                                              capsys: pytest.CaptureFixture[str]) -> None:
    """350 ms 前进后两轮已停稳；单流在 0.50 至 1.10 s 缺样，恢复后仍应标该流失败。"""
    from nrf_jog import JogSamples, _report
    data = JogSamples()
    for tick in range(17):
        at = tick / 10
        data.feed(nm.TLM_STATE, (tick * 100,) + (0,) * 9, at)
        gap = 6 <= tick <= 10
        if not (gap and missing == "enc"):
            count = 1000 if tick >= 3 else 0
            data.feed(nm.TLM_ENCODER, (tick * 100000, count, -count), at)
        if not (gap and missing == "tof"):
            for row in range(8):
                data.feed(nm.TLM_TOF_ROW, (tick, row) + (tick,) * 8, at)
    assert _report(data, .2, 350, 1.6, 100, 100, True) is (missing is None)
    output = capsys.readouterr().out
    if missing:
        assert f"{missing} max_gap_ms=600 covered=False" in output
    # 所有收齐的矩阵都能留档，每个帧号只出现一次，含之前只保留的各段末帧。
    recorded = [int(seq) for seq in re.findall(r"\b(?:last_)?seq=(\d+) rx_ms=", output)]
    assert recorded == [tick for tick in range(17) if not (missing == "tof" and 6 <= tick <= 10)]
    assert "tof during last_seq=5" in output


@pytest.mark.parametrize("left,right,wrong,passed", [
    (100, 0, False, True), (0, -120, False, True), (-100, -50, False, True),
    (100, -120, False, True), (100, -120, True, False), (100, 0, True, False)])
def test_wheel_directions_and_stationary_side(left: int, right: int, wrong: bool, passed: bool,
                                             capsys: pytest.CaptureFixture[str]) -> None:
    """T7 的 A=右、B=左镜像映射；未驱动侧中途动过又回零同样不合格。"""
    from nrf_jog import JogSamples, _report
    data = JogSamples()
    for tick in range(12):
        at = tick / 10
        a, b = (0, 0) if tick <= 2 else (right * 10, -left * 10)
        if wrong:
            a = -a if right else (95 if tick == 4 else 0)
        data.feed(nm.TLM_STATE, (100*tick,) + (0,)*9, at)
        data.feed(nm.TLM_ENCODER, (100000*tick, a, b), at)
    assert _report(data, .2, 350, 1.1, left, right, False) is passed
    assert "tof before" not in capsys.readouterr().out
