"""用离线遥测和虚拟车验证调试采集，依据 nrf-link.md §3.1。"""
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from legacy_radio import nrf_inertial as inertial
import nrf_msg as nm
from test_nrf_diag import Board


def test_heading_uses_continuous_unwrapped_samples(capsys: pytest.CaptureFixture[str]) -> None:
    """从 +179° 经 −179° 再到 −177°，正向 4°，MCU 毫秒时钟自然过零。"""
    samples = inertial.InertialSamples()
    for at, stamp, yaw in ((.05, 0xffffffec, 17900), (.10, 30, -17900), (.15, 80, -17700)):
        samples.add(nm.TLM_HWT101, (stamp, yaw, 100), at)
    assert samples.report(.06, .12, .16, frozenset({'hwt101'}))
    output = capsys.readouterr().out
    assert 'yaw_delta_deg=4.00' in output and 'mcu_ms=30' in output and 'rx_ms=40' in output
    assert 'drive_yaw_delta_deg=2.00' in output


def test_source_gap_suppresses_unwrap_even_when_packets_arrive_together(capsys: pytest.CaptureFixture[str]) -> None:
    """无线缓存批量交付时，车端样本相差 0.5 s 也须报告无连续航向。"""
    samples = inertial.InertialSamples()
    for at, stamp, yaw in ((.05, 10, 17800), (.10, 510, -17900), (.15, 560, -17700)):
        samples.add(nm.TLM_HWT101, (stamp, yaw, 100), at)
    assert not samples.report(.06, .12, .16, frozenset({'hwt101'}))
    assert 'yaw_delta_deg=unavailable' in capsys.readouterr().out


def test_capture_selects_exact_mask_renews_and_releases(monkeypatch: pytest.MonkeyPatch,
                                                        capsys: pytest.CaptureFixture[str]) -> None:
    """静置采集编码器长于一轮续租，协议只使用能力查询和所选位的租约。"""
    board = Board()
    monkeypatch.setattr(inertial, 'time', board)
    assert inertial.run_capture(board, 2, frozenset({'enc'}))
    assert board.calls == [(nm.PARAM_GET, 240), (nm.DIAG_SUB, 4, 2), (nm.DIAG_SUB, 4, 2), (nm.DIAG_SUB, 0, 0)]
    assert 'B_counts=0' in capsys.readouterr().out
    assert board.diagnostics is None and not board.monitor_debug_only


class InstrumentedBoard(Board):
    """无线边界模拟 BMI323、HWT101 和点阵的中档流，允许单通道停止发布或进入比赛。"""

    mode_at: float = float("inf")
    hwt_until: float = float("inf")
    interrupt_at: float = float("inf")

    def sleep(self, seconds: float) -> None:
        """推进 PC 时钟；同步交付真实字段布局，让接收器按主控时标过滤重发。"""
        self.clock += seconds
        if self.clock > self.interrupt_at:
            raise KeyboardInterrupt
        if self.diagnostics is None:
            return
        stamp = int(self.clock * 1000)
        state = (stamp, int(self.clock >= self.mode_at)) + (0,) * 8
        self.latest[nm.TLM_STATE] = state
        self.diagnostics.feed(nm.TLM_STATE, state, self.clock)
        if self.clock < self.hwt_until:
            # 航向时标每 50 ms 推进；相同样本重复上报不算新数据。
            self.diagnostics.feed(nm.TLM_HWT101, (stamp // 50 * 50, 100, -50), self.clock)
        self.diagnostics.feed(nm.TLM_IMU, (stamp * 1000, 1, 2, 1000, 4, 5, 6), self.clock)
        self.diagnostics.feed(nm.TLM_ENCODER, (stamp * 1000, 1, -1), self.clock)
        for row in range(8):
            self.diagnostics.feed(nm.TLM_TOF_ROW, (stamp // 200, row) + (580,) * 8, self.clock)


def test_hwt_only_writes_nothing_and_reports_fresh_samples(monkeypatch: pytest.MonkeyPatch,
                                                          capsys: pytest.CaptureFixture[str]) -> None:
    """主控主动发布 HWT，不应因本次采集而查询能力、打开其他订阅或发送停车。"""
    board = InstrumentedBoard()
    monkeypatch.setattr(inertial, "time", board)
    assert inertial.run_capture(board, .6, frozenset({"hwt101"}))
    output = capsys.readouterr().out
    assert board.calls == [] and 'yaw_delta_deg=0.00' in output and 'acc_mg=' not in output
    assert output.count('yaw_cdeg=100') == 12


def test_combined_capture_rejects_hwt_offline_at_end(monkeypatch: pytest.MonkeyPatch,
                                                    capsys: pytest.CaptureFixture[str]) -> None:
    """即使其余三流全程持续交付，单个选中通道在中途掉线也不能报整步成功。"""
    board = InstrumentedBoard()
    board.hwt_until = .4
    monkeypatch.setattr(inertial, "time", board)
    assert not inertial.run_capture(board, 1.0, frozenset(inertial.STREAM_IDS))
    assert board.calls == [(nm.PARAM_GET, 240), (nm.DIAG_SUB, 7, 2), (nm.DIAG_SUB, 0, 0)]
    output = capsys.readouterr().out
    assert 'yaw_delta_deg=unavailable' in output and 'grid_seq=' in output and 'gyro_mdps=(4, 5, 6)' in output


@pytest.mark.parametrize("switch_at,expected", [
    (0, []), (.3, [(nm.PARAM_GET, 240), (nm.DIAG_SUB, 1, 2)])])
def test_capture_never_transmits_in_match(monkeypatch: pytest.MonkeyPatch, switch_at: float,
                                         expected: list[tuple[int, ...]]) -> None:
    """首状态为比赛不发任何包；采集中切换比赛也不得发送续订或停订。"""
    board = InstrumentedBoard()
    board.mode_at = switch_at
    monkeypatch.setattr(inertial, "time", board)
    assert not inertial.run_capture(board, 2.0, frozenset({"imu"}))
    assert board.calls == expected and board.diagnostics is None and not board.monitor_debug_only


def test_interrupted_capture_releases_lease_and_listener(monkeypatch: pytest.MonkeyPatch) -> None:
    """操作员中断后清理已有调试租约、释放接收器，然后向终端传播中断。"""
    board = InstrumentedBoard()
    board.interrupt_at = .1
    monkeypatch.setattr(inertial, "time", board)
    with pytest.raises(KeyboardInterrupt):
        inertial.run_capture(board, 2.0, frozenset({"imu"}))
    assert board.calls[-1] == (nm.DIAG_SUB, 0, 0)
    assert board.diagnostics is None and not board.monitor_debug_only


def test_single_new_hwt_time_cannot_verify_a_running_channel(monkeypatch: pytest.MonkeyPatch) -> None:
    """刚进窗口时仅更新一次，后续一直静默；即使窗口小于 0.4 s 也无法证明时标推进。"""
    board = InstrumentedBoard()
    board.hwt_until = .08
    monkeypatch.setattr(inertial, "time", board)
    assert not inertial.run_capture(board, .2, frozenset({"hwt101"}))
    assert not board.calls


@pytest.mark.parametrize("fail_at,expected", [
    ("version", [(nm.PARAM_GET, 240)]),
    ("start", [(nm.PARAM_GET, 240), (nm.DIAG_SUB, 1, 2), (nm.DIAG_SUB, 0, 0)]),
    ("stop", [(nm.PARAM_GET, 240), (nm.DIAG_SUB, 1, 2), (nm.DIAG_SUB, 0, 0)]),
])
def test_capture_requires_compatible_firmware_and_confirmed_lease(monkeypatch: pytest.MonkeyPatch,
                                                                 fail_at: str,
                                                                 expected: list[tuple[int, ...]]) -> None:
    """不兼容固件不得开订；首订丢 ACK 仍清租，停订丢 ACK 不报告整个操作成功。"""
    board = InstrumentedBoard()
    exchange = board.send_cmd

    def send_cmd(mid: int, *fields: int) -> tuple[bool, int, tuple[int, ...] | None]:
        """在虚拟车上分别注入旧参数或无线丢 ACK，记录真正尝试的命令编号。"""
        result = exchange(mid, *fields)
        if mid == nm.PARAM_GET and fail_at == "version":
            return True, 1, (1, fields[0], 1, 0)
        if mid == nm.DIAG_SUB and fail_at == ("start" if fields[0] else "stop"):
            return False, 1, None
        return result

    monkeypatch.setattr(board, "send_cmd", send_cmd)
    monkeypatch.setattr(inertial, "time", board)
    assert not inertial.run_capture(board, .5, frozenset({"imu"}))
    assert board.calls == expected and board.diagnostics is None and not board.monitor_debug_only
