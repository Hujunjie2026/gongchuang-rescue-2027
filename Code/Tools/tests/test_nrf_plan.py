"""无线计划的验收：后续坏步骤必须在起步前发现，单步失败必须中止整份计划。"""
import json
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import nrf_plan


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
    def refused(link: object, left: int, right: int, duration: int) -> bool:
        """记录唯一发送的动作，模拟遥测未通过验收。"""
        calls.append((left, right, duration))
        return False
    monkeypatch.setattr(nrf_plan, "run_wheels", refused)
    assert not nrf_plan.run_plan(None, nrf_plan.load_plan(path))
    assert calls == [(100, 100, 3000)]
