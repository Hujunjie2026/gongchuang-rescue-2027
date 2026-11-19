"""全器件监视只读边界：实物缺席、比赛禁止上行与断链，见 nrf-link.md。"""
import pytest
import time
from test_nrf_diag import Board
import nrf_diag as diag
import nrf_msg as nm
from nrf_term import encode_frame


def test_debug_missing_imu_still_shows_encoders(monkeypatch: pytest.MonkeyPatch) -> None:
    """未安装 IMU 不应中止已正常回报的两个编码器。"""
    board = Board()
    monkeypatch.setattr(diag, "time", board)
    assert diag.run_all(board, 2)
    assert board.calls == [(nm.PARAM_GET, 240), (nm.DIAG_SUB, 15, 2),
                           (nm.DIAG_SUB, 15, 2), (nm.DIAG_SUB, 0, 0)]


def test_match_only_listens(monkeypatch: pytest.MonkeyPatch) -> None:
    """即使缺少详细诊断，比赛状态下也不查询能力、不订阅。"""
    board = Board()
    def sleep_match(seconds: float) -> None:
        """让虚拟设备只发布比赛状态，不模拟任何上行。"""
        board.clock += seconds
        state = (int(board.clock * 1000), 1) + (0,) * 8
        board.latest[nm.TLM_STATE] = state
        board.diagnostics.feed(nm.TLM_STATE, state, board.clock)
    monkeypatch.setattr(board, "sleep", sleep_match)
    monkeypatch.setattr(diag, "time", board)
    assert diag.run_all(board, 1)
    assert not board.calls


@pytest.mark.parametrize("passive", [False, True])
def test_match_transition_keeps_receiving_without_renew_or_stop(monkeypatch: pytest.MonkeyPatch,
                                                               passive: bool) -> None:
    """调试订阅后切换比赛，固件自行撤销订阅，终端继续接收、不得为旧租约发送停订。"""
    board = Board()
    def sleep_transition(seconds: float) -> None:
        """模拟进入比赛后仍然有编码器被动遥测。"""
        board.clock += seconds
        mode = int(board.clock >= 0.4)
        state = (int(board.clock * 1000), mode) + (0,) * 8
        board.latest[nm.TLM_STATE] = state
        board.diagnostics.feed(nm.TLM_STATE, state, board.clock)
        board.diagnostics.feed(nm.TLM_ENCODER, (int(board.clock * 1e6), 123, 456), board.clock)
    monkeypatch.setattr(board, "sleep", sleep_transition)
    monkeypatch.setattr(diag, "time", board)
    monitor = diag.listen_all if passive else diag.run_all
    assert monitor(board, 2)
    assert board.calls == ([] if passive else [(nm.PARAM_GET, 240), (nm.DIAG_SUB, 15, 2)])


def test_mode_change_discards_partial_grid_and_old_samples() -> None:
    """比赛第一张图不能拼入调试阶段的七行，也不能用调试阶段的样本算轮速。"""
    d = diag.Diagnostics()
    d.feed(nm.TLM_STATE, (10, 0) + (0,) * 8, 0.0)
    for row in range(7):
        d.feed(nm.TLM_TOF_ROW, (20, row) + (280,) * 8, 0.01)
    d.feed(nm.TLM_ENCODER, (25, 2, 3), 0.02)
    d.feed(nm.TLM_HWT101, (10, 20, 30), 0.03)
    d.feed(nm.TLM_STATE, (50, 1) + (0,) * 8, 0.05)
    d.feed(nm.TLM_TOF_ROW, (20, 7) + (280,) * 8, 0.06)
    d.feed(nm.TLM_ENCODER, (50, 3, 4), 0.07)
    assert not d.grid and d.tof.partial == 1 and d.resets == 0
    assert d.previous_encoder is None and nm.TLM_HWT101 not in d.latest


@pytest.mark.parametrize("extra", [[], ["--passive"]])
def test_passive_radio_receives_state_and_never_writes_bytes(monkeypatch: pytest.MonkeyPatch, extra: list[str]) -> None:
    """在真实帧解析边界验证从调试转比赛的全被动模式不调用串口 write。"""
    class Radio:
        """每 10 ms 输入一个合法状态帧；记录所有尝试写出的字节。"""
        in_waiting = 0
        def __init__(self) -> None:
            self.idx = 0
            self.writes: list[bytes] = []
        def read(self, size: int) -> bytes:
            """先产生调试状态，再产生比赛状态。"""
            time.sleep(.01)
            self.idx += 1
            payload = nm.pack(nm.TLM_STATE, self.idx * 10, int(self.idx >= 5), *([0] * 8))
            return encode_frame(nm.TLM_STATE, self.idx % 256, payload)
        def write(self, data: bytes) -> None:
            """记录上行，任何一条都应导致本测试不通过。"""
            self.writes.append(data)
    radio = Radio()
    import nrf_term
    import sys
    monkeypatch.setattr(radio, "close", lambda: None, raising=False)
    monkeypatch.setattr(nrf_term, "open_port", lambda *_: radio)
    monkeypatch.setattr(sys, "argv", ["nrf_term", "--port", "unused", "--all", "--seconds", ".25", *extra])
    nrf_term.main()
    assert radio.idx >= 5 and not radio.writes


def test_listener_recovers_without_pc_intervention(monkeypatch: pytest.MonkeyPatch,
                                                   capsys: pytest.CaptureFixture[str]) -> None:
    """模拟赛前无信号、热身时长间隙和主控重启，监听不能退出或写上行。"""
    board = Board()
    def receive(seconds: float) -> None:
        """在第 3 秒和第 7 秒发布状态，中间空窗超过状态新鲜阈值。"""
        board.clock += seconds
        if board.clock in (3, 7):
            board.diagnostics.feed(nm.TLM_STATE, (100 if board.clock == 3 else 1, 1) + (0,) * 8, board.clock)
    monkeypatch.setattr(board, "sleep", receive)
    monkeypatch.setattr(diag, "time", board)
    assert diag.listen_all(board, 7)
    assert board.clock == 7 and not board.calls and board.diagnostics is None
    assert "state_samples=2 max_state_gap_ms=4000 observed_reboots=1" in capsys.readouterr().out


def test_silent_listener_does_not_claim_reception(monkeypatch: pytest.MonkeyPatch) -> None:
    """监听窗口全程无广播时不应误报成功，也不能用探测或订阅唤醒车辆。"""
    board = Board()
    monkeypatch.setattr(board, "sleep", lambda seconds: setattr(board, "clock", board.clock + seconds))
    monkeypatch.setattr(diag, "time", board)
    assert not diag.listen_all(board, 3)
    assert board.clock == 3 and not board.calls


@pytest.mark.parametrize("new_ms", [30, 8000])
def test_unlock_after_radio_gap_counts_one_reboot(new_ms: int) -> None:
    """断链后已启动变为等待按键即证明发生复位，与新 uptime 是否较小无关。"""
    data = diag.Diagnostics()
    for at, uptime, started in ((0, 2000, 0), (1, 3000, 1), (11, new_ms, 0)):
        data.feed(nm.TLM_STATE, (uptime, started) + (0,) * 8, at)
    assert data.resets == 1


def test_no_fresh_state_means_no_commands(monkeypatch: pytest.MonkeyPatch) -> None:
    """缓存里的上次调试模式不构成当前的发包许可。"""
    board = Board()
    monkeypatch.setattr(board, "sleep", lambda s: setattr(board, "clock", board.clock + s))
    monkeypatch.setattr(diag, "time", board)
    assert not diag.run_all(board, 1)
    assert not board.calls


def test_unsupported_capability_does_not_start_lease(monkeypatch: pytest.MonkeyPatch) -> None:
    """能力版本不兼容应失败，不发送订阅或假称采集成功。"""
    board = Board()
    def unsupported(mid: int, pid: int) -> tuple[bool, int, tuple[int, ...]]:
        """手工构造板端未知参数应答。"""
        board.calls.append((mid, pid))
        return True, 1, (1, pid, 1, 0)
    monkeypatch.setattr(board, "send_cmd", unsupported)
    monkeypatch.setattr(diag, "time", board)
    assert not diag.run_all(board, 1)
    assert board.calls == [(nm.PARAM_GET, 240)]


def test_subscription_ack_without_any_diagnostics_is_not_success(monkeypatch: pytest.MonkeyPatch) -> None:
    """上行 ACK 和状态广播都正常但未收到任何诊断字段，仍必须报告读取失败。"""
    board = Board()
    def state_only(seconds: float) -> None:
        """只返回调试状态，模拟诊断报文丢失。"""
        board.clock += seconds
        state = (int(board.clock * 1000),) + (0,) * 9
        board.latest[nm.TLM_STATE] = state
        board.diagnostics.feed(nm.TLM_STATE, state, board.clock)
    monkeypatch.setattr(board, "sleep", state_only)
    monkeypatch.setattr(diag, "time", board)
    assert not diag.run_all(board, 1)
    assert board.calls[-1] == (nm.DIAG_SUB, 0, 0)
