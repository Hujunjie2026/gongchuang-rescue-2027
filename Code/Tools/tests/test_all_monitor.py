"""全器件监视只读边界：实物缺席、比赛禁止上行与断链，见 nrf-link.md。"""
import pytest
import time
from pathlib import Path
from test_nrf_diag import Board
import nrf_diag as diag
import nrf_msg as nm
from nrf_term import encode_frame


def test_debug_missing_imu_still_shows_encoders(monkeypatch: pytest.MonkeyPatch) -> None:
    """未安装 IMU 不应中止已正常回报的两个编码器。"""
    board = Board()
    monkeypatch.setattr(diag, "time", board)
    assert diag.run_all(board, 2)
    assert not board.calls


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
    assert not board.calls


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


@pytest.mark.parametrize("extra", [[], ["--all"], ["--all", "--passive"]])
def test_passive_radio_receives_state_and_never_writes_bytes(monkeypatch: pytest.MonkeyPatch, extra: list[str],
                                                             tmp_path: Path) -> None:
    """在真实帧解析边界验证从调试转比赛的全被动模式不调用串口 write。"""
    class Radio:
        """每 10 ms 输入一个合法状态帧；记录所有尝试写出的字节。"""
        in_waiting = 0
        def __init__(self) -> None:
            self.idx = 0
            self.writes: list[bytes] = []
            self.stream = bytearray()
        def read(self, size: int) -> bytes:
            """先产生调试状态，再产生比赛状态。"""
            time.sleep(.01)
            self.idx += 1
            payload = nm.pack(nm.TLM_STATE, self.idx * 10, int(self.idx >= 5), *([0] * 8))
            data = encode_frame(nm.TLM_STATE, self.idx % 256, payload)
            data += encode_frame(nm.TLM_ROUTE, self.idx % 256,
                                 nm.pack(nm.TLM_ROUTE, self.idx, 17, 17, 4, 3, 2, 1, 6))
            self.stream.extend(data)
            return data
        def write(self, data: bytes) -> None:
            """记录上行，任何一条都应导致本测试不通过。"""
            self.writes.append(data)
    radio = Radio()
    import nrf_term
    import sys
    monkeypatch.setattr(radio, "close", lambda: None, raising=False)
    monkeypatch.setattr(nrf_term, "open_port", lambda *_: radio)
    monkeypatch.setattr(sys, "argv", ["nrf_term", "--port", "unused", "--seconds", ".25",
                                     "--save", str(tmp_path / "radio.bin"), *extra])
    nrf_term.main()
    assert radio.idx >= 5 and not radio.writes
    assert (tmp_path / "radio.bin").read_bytes() == radio.stream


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


def test_monitor_accepts_state_without_querying_missing_sensors(monkeypatch: pytest.MonkeyPatch) -> None:
    """外设缺失时持续监视主控，不能向车辆探测或订阅。"""
    board = Board()
    def state_only(seconds: float) -> None:
        """只返回调试状态，模拟诊断报文丢失。"""
        board.clock += seconds
        state = (int(board.clock * 1000),) + (0,) * 9
        board.latest[nm.TLM_STATE] = state
        board.diagnostics.feed(nm.TLM_STATE, state, board.clock)
    monkeypatch.setattr(board, "sleep", state_only)
    monkeypatch.setattr(diag, "time", board)
    assert diag.run_all(board, 1)
    assert not board.calls

def test_route_stage_reason_and_expiry() -> None:
    """轮号、结束原因和曾经运行的证据独立于 START 回执；过期快照不能维持运行显示。"""
    from device_view import render_devices
    data = diag.Diagnostics()
    for phase, reason, flags, expected in ((2, 0, 0, "预检中"), (3, 0, 1, "运行中"),
                                            (4, 2, 3, "STOP"), (4, 4, 2, "预检失败")):
        stamp = data.fresh[nm.TLM_ROUTE] + 1
        data.feed(nm.TLM_ROUTE, (stamp, 93, 93 if phase == 4 else 0, phase, reason, flags, 2 if phase == 4 else 0, 1), 0.)
        line = next(x for x in render_devices(data, 0.) if x.startswith("路线"))
        assert expected in line and "run_id=0x0000005d" in line
        if phase == 4:
            assert "待归档轮号=0x5d" in line and "归档标志=存满" in line
    assert "路线 stale" in render_devices(data, 2.0)

@pytest.mark.parametrize("media,label", [(0, "尚未探测"), (1, "无卡"), (2, "有卡就绪"),
                                          (3, "写入中"), (4, "已满"), (5, "写入错误"), (6, "已停止"),
                                          (7, "禁写"), (8, "卡内已有待取档"), (9, "写队列背压")])
def test_live_motion_independent_of_tf(media: int, label: str) -> None:
    """在相同运行阶段回放不同 TF 状态，PC 同时显示两项。"""
    from device_view import render_devices
    data = diag.Diagnostics()
    data.feed(nm.TLM_ROUTE, (10, 8, 0, 3, 0, 1, 0, media), 0.0)
    line = next(x for x in render_devices(data, 0.0) if x.startswith("路线"))
    assert "运行中" in line and f"TF={label}" in line
