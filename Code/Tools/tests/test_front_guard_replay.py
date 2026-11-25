"""T7 落地背景与人工构造的 field5 直行、姿态和采集时序，均在 PC 离线运行。"""
from pathlib import Path
import sys

import pytest

TOOLS = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(TOOLS))
from front_guard_replay import FrontGuardReplay, Grid, ground_grids, near_rows, wide

GROUND = TOOLS.parents[1] / "Docs/tests/data/T7"
PANEL = (200,) * 40 + (4000,) * 24
CHANGED = (199,) + PANEL[1:]


@pytest.mark.parametrize("name,n,peak", [
    ("wheels-ground-20261117.txt", 3, 16),
    ("wheels-ground-30pct-20261117.txt", 6, 14),
    ("wheels-inertial-ground-20261118.txt", 16, 28),
])
def test_actual_ground(name: str, n: int, peak: int) -> None:
    """按原始记录核对矩阵数、近点峰值及每一帧空间判定，不用无线汇总数补帧。"""
    rows = [near_rows(mm) for mm in ground_grids(GROUND / name)]
    assert len(rows) == n and max(map(sum, rows)) == peak
    assert not any(map(wide, rows))


def test_spatial_limits() -> None:
    """固定分母，验证门限端点、下方地面、窄目标及无效点。"""
    assert wide(near_rows(PANEL)) and wide(near_rows((20,) * 64))
    for mm in [(201,) * 64, (19,) * 64, (0, 4000) * 32, (200,) * 39 + (4000,) * 25,
               (4000,) * 24 + (120,) * 40, ((120,) * 5 + (0,) * 3) * 8]:
        assert not wide(near_rows(mm))


def observe(guard: FrontGuardReplay, frame: Grid, *, leg: int | None = 0,
            start: int = 0, age: int = 0, imu_offset: int = 0,
            acc: tuple[int, int, int] | None = (-5, 10, -1007)) -> bool:
    """构造同一 MCU 时基的合成采集事件，年龄及相对 IMU 时差单位 µs。"""
    return guard.observe(forward_leg=leg, leg_start_us=start, now_us=frame.us + age,
                         grid=frame, imu_us=frame.us + imu_offset, acc_mg=acc)


def test_two_distinct_reads_then_latch() -> None:
    """seq 回绕、同读重复轮询及缓存帧均不能单独确认；确认后滑出条件仍锁存。"""
    guard = FrontGuardReplay()
    first = Grid(0xfffffffe, 100_000, PANEL)
    assert not observe(guard, first)
    assert not observe(guard, first)
    assert not observe(guard, Grid(0xffffffff, 166_000, PANEL))
    assert observe(guard, Grid(0, 232_000, CHANGED))
    assert observe(guard, Grid(1, 299_000, (0,) * 64), leg=None, acc=None)
    assert not observe(FrontGuardReplay(), Grid(1, 299_000, CHANGED))


@pytest.mark.parametrize("seq,delta", [(2, 66_000), (1, 10_000), (1, 110_000), (1, 0)])
def test_distinct_acquisitions_required(seq: int, delta: int) -> None:
    """跳读、同时间戳、时间过近或过远均打断确认。"""
    guard = FrontGuardReplay()
    assert not observe(guard, Grid(0, 100_000, PANEL))
    assert not observe(guard, Grid(seq, 100_000 + delta, CHANGED))


@pytest.mark.parametrize("conditions", [
    {"leg": None}, {"leg": 1}, {"leg": 2, "start": 166_001}, {"age": 100_001},
    {"age": 21_000}, {"age": 40_000, "imu_offset": 40_000}, {"imu_offset": 1000},
    {"acc": None}, {"acc": (250, 0, -970)}, {"acc": (0, 990, -10)},
    {"acc": (0, 0, 1000)},
])
def test_invalid_observation_breaks_confirmation(conditions: dict) -> None:
    """非正向段、陈旧、不配对、倾斜、翻转或无 IMU 均切断连续观测。"""
    guard = FrontGuardReplay()
    assert not observe(guard, Grid(0, 100_000, PANEL))
    assert not observe(guard, Grid(1, 166_000, CHANGED), **conditions)
    assert not observe(guard, Grid(2, 232_000, PANEL))


def test_forward_legs_do_not_share_evidence() -> None:
    """相邻两张观测属于不同正向段时，只能在各自段内开始确认。"""
    guard = FrontGuardReplay()
    assert not observe(guard, Grid(0, 100_000, PANEL))
    assert not observe(guard, Grid(1, 166_000, CHANGED), leg=2, start=150_000)
    assert observe(guard, Grid(2, 232_000, PANEL), leg=2, start=150_000)
