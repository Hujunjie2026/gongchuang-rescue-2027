"""无线全器件视图行为：真实计数/采样时差、重组后的完整距离帧和失效显示。"""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import nrf_msg as nm
from nrf_diag import Diagnostics
from device_view import render_devices


def test_signed_wheel_rpm_across_counter_and_clock_wrap() -> None:
    """100 ms 内正反各 6400 计数，按标称传动比应为 +60 / −60 rpm。"""
    d = Diagnostics()
    d.feed(nm.TLM_ENCODER, (50000, -2147480248, -6400), 1.0)
    d.previous_encoder = (0x100000000 - 50000, 2147480648, 0)
    line = next(s for s in render_devices(d, 1.01) if s.startswith("MG370"))
    assert "rpm(A,B)=(60.0,-60.0)" in line


def test_complete_grid_visible_without_reporting_old_values_as_live() -> None:
    """只收七行时没有完整点阵；凑齐后可读，断流后保留过期状态但不保留伪实时距离。"""
    d = Diagnostics()
    for row in range(7):
        d.feed(nm.TLM_TOF_ROW, (81, row, *(795,) * 8), 1.0)
    assert "795" not in " ".join(render_devices(d, 1.0))
    d.feed(nm.TLM_TOF_ROW, (81, 7, *(987,) * 8), 1.01)
    assert "987" in " ".join(render_devices(d, 1.02))
    lines = " ".join(render_devices(d, 10.0))
    assert "SEN0628 stale" in lines and "987" not in lines


def test_battery_unsampled_and_imu_offline_do_not_imply_zero_values() -> None:
    """ADC 读失败、健康位离线时，不以 0 V 或零加速度冒充测量。"""
    d = Diagnostics()
    d.feed(nm.TLM_STATE, (10, 0, 0, 0, 15, 0, 7, 0, 0, 2), 5)
    d.feed(nm.TLM_HEALTH, (10, 2, 0, 4, 65535, 21), 5)
    lines = " ".join(render_devices(d, 5))
    assert "vbat=unavailable" in lines and "BMI323 offline" in lines
