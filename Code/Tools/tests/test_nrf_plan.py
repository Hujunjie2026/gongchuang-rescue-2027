"""无线计划的验收：后续坏步骤必须在起步前发现，单步失败必须中止整份计划。"""
import json
import sys
from pathlib import Path
from unittest.mock import Mock

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import nrf_plan
import nrf_term


def test_invalid_late_step_is_rejected(tmp_path: Path) -> None:
    """完整校验调用一次，后段错字或超范围的值不能被当成可执行计划。"""
    path = tmp_path / "plan.json"
    path.write_text(json.dumps([{"wheels": [80, 80, 3000]}, {"wheels": [True, 80, 600]}]))
    with pytest.raises(ValueError, match="2"):
        nrf_plan.load_plan(path)


def test_duplicate_field_cannot_override_stop(tmp_path: Path) -> None:
    """混入同名动作的 JSON 必须整份拒绝，不允许后一个动作覆盖停车。"""
    path = tmp_path / "plan.json"
    path.write_text('[{"wheels":[0,0,0],"wheels":[100,100,3000]}]')
    with pytest.raises(ValueError, match="重复"):
        nrf_plan.load_plan(path)


def test_failed_step_never_starts_next(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """第一步失去确认，后续已经通过语法校验的反转指令也不得下发。"""
    path = tmp_path / "plan.json"
    path.write_text('[{"wheels":[100,100,3000]},{"wheels":[-100,100,1000]}]')
    calls = []
    def refused(link: object, left: int, right: int, duration: int, *, require_streams: frozenset[str]) -> bool:
        """记录唯一发送的动作，模拟遥测未通过验收。"""
        assert require_streams == {"enc", "tof"}
        calls.append((left, right, duration))
        return False
    monkeypatch.setattr(nrf_plan, "run_wheels", refused)
    assert not nrf_plan.run_plan(None, nrf_plan.load_plan(path))
    assert calls == [(100, 100, 3000)]


def test_plan_uses_each_steps_own_streams(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """整份计划先校验，再按每一步各自选择的时长和通道调用监视、采样、运动。"""
    path = tmp_path / "plan.json"
    path.write_text(json.dumps([{"monitor_s": 0.5}, {"capture_s": 3, "streams": ["hwt101"]},
                                {"wheels": [100, -100, 500], "streams": ["enc", "imu", "hwt101"]}]))
    calls = Mock()
    for name in ("run_all", "run_capture", "run_wheels"):
        monkeypatch.setattr(nrf_plan, name, getattr(calls, name))
    assert nrf_plan.run_plan(None, nrf_plan.load_plan(path))
    calls.run_all.assert_called_once_with(None, 0.5)
    calls.run_capture.assert_called_once_with(None, 3, frozenset({"hwt101"}))
    calls.run_wheels.assert_called_once_with(None, 100, -100, 500, require_streams=frozenset({"enc", "imu", "hwt101"}))


@pytest.mark.parametrize("bad", [
    {"capture_s": 1, "streams": None}, {"capture_s": True}, {"capture_s": 0},
    {"capture_s": 1, "streams": "imu"}, {"capture_s": 1, "streams": ["imu", "imu"]},
    {"wheels": [20, 20, 10], "streams": ["hwt101"]}, {"capture_s": 1, "streams": ["health"]},
    {"monitor_s": 1, "streams": ["enc"]}, {"capture_s": 1, "streams": [{}]},
])
def test_invalid_sensor_plan_fails_before_open(tmp_path: Path, bad: dict, monkeypatch: pytest.MonkeyPatch) -> None:
    """运动之后的非法通道或时长，必须在打开串口前使整份计划失败。"""
    path = tmp_path / "plan.json"
    path.write_text(json.dumps([{"wheels": [100, 100, 100]}, bad]))
    monkeypatch.setattr(sys, "argv", ["nrf_term", "--port", "unused", "--plan", str(path)])
    monkeypatch.setattr(nrf_term, "open_port", lambda *_: pytest.fail("unexpected serial open"))
    with pytest.raises(SystemExit) as caught:
        nrf_term.main()
    assert caught.value.code == 2


@pytest.mark.parametrize("args", [
    ["--capture", "nan"], ["--capture", "0"], ["--capture", "1", "--all"],
    ["--capture", "1", "--passive"], ["--capture", "1", "--diag", "mid"],
    ["--capture", "1", "--jog", "100", "500"], ["--capture", "1", "--streams", ""],
    ["--wheels", "100", "100", "500", "--streams", "imu,hwt101"], ["--diag", "mid", "--streams", "hwt101"],
])
def test_invalid_sensor_cli_fails_before_open(args: list[str], monkeypatch: pytest.MonkeyPatch) -> None:
    """静置、运动和比赛监听的用户输入互斥，非法值不应抵达链路。"""
    monkeypatch.setattr(sys, "argv", ["nrf_term", "--port", "unused", *args])
    monkeypatch.setattr(nrf_term, "open_port", lambda *_: pytest.fail("unexpected serial open"))
    with pytest.raises(SystemExit) as caught:
        nrf_term.main()
    assert caught.value.code == 2


@pytest.mark.parametrize("args,names", [
    (["--capture", "2"], {"imu", "hwt101"}),
    (["--capture", "2", "--streams", "tof"], {"tof"}),
    (["--wheels", "100", "-80", "400"], {"enc", "tof"}),
    (["--jog", "100", "400", "--streams", "hwt101,enc,imu"], {"enc", "imu", "hwt101"}),
])
def test_cli_passes_selected_streams(args: list[str], names: set[str], monkeypatch: pytest.MonkeyPatch) -> None:
    """经过真实 CLI 入口验证默认值和显式通道，使用模拟链路避免访问实物。"""
    link = Mock()
    link.rx.stats.good_frames = link.rx.stats.lost_frames = 0
    link.counts = {}
    monkeypatch.setattr(nrf_term, "open_port", Mock())
    monkeypatch.setattr(nrf_term, "Link", Mock(return_value=link))
    capture, wheels = Mock(return_value=True), Mock(return_value=True)
    monkeypatch.setattr(nrf_term, "run_capture", capture)
    monkeypatch.setattr(nrf_term, "run_wheels", wheels)
    monkeypatch.setattr(sys, "argv", ["nrf_term", "--port", "unused", *args])
    nrf_term.main()
    if args[0] == "--capture":
        capture.assert_called_once_with(link, 2, frozenset(names))
        wheels.assert_not_called()
    else:
        wheels.assert_called_once_with(link, 100, 100 if args[0] == "--jog" else -80, 400,
                                       require_streams=frozenset(names))
        capture.assert_not_called()
