"""电脑端无线测试步骤。协议见 Docs/protocols/nrf-link.md，执行器边界沿用 nrf_jog。"""
from __future__ import annotations

import json
from dataclasses import dataclass
from pathlib import Path
from typing import TYPE_CHECKING

from nrf_diag import run_all
from .nrf_inertial import STREAM_IDS, run_capture
from .nrf_jog import run_wheels, valid_wheels

if TYPE_CHECKING:
    from nrf_term import Link

WHEEL_STREAMS = ("enc", "tof")  # 原双轮命令默认验收编码器和完整点阵。
INERTIAL_STREAMS = ("imu", "hwt101")  # 静置验收默认覆盖两只惯性传感器。


@dataclass(frozen=True)
class WheelStep:
    """双轮占空比（‰）、时长（ms）和本段必须采到的通道。"""

    left: int
    right: int
    duration_ms: int
    streams: frozenset[str]


@dataclass(frozen=True)
class CaptureStep:
    """调试模式只读采集的时长（秒）及要求覆盖的通道。"""

    seconds: float
    streams: frozenset[str]


Step = WheelStep | CaptureStep | float  # 原 monitor_s 步骤只携带秒数。


def parse_streams(values: object, *, motion: bool) -> frozenset[str]:
    """打开串口前校验 CLI/JSON 通道名称并返回集合；运动验收必须包含 enc。"""
    if not isinstance(values, (list, tuple)) or not values:
        raise ValueError("streams 需要非空的通道名称列表")
    if any(not isinstance(name, str) or name not in STREAM_IDS for name in values):
        raise ValueError(f"streams 仅接受 {', '.join(STREAM_IDS)}")
    names = frozenset(values)
    if len(names) != len(values):
        raise ValueError("streams 含重复通道")
    if motion and "enc" not in names:
        raise ValueError("运动步骤的 streams 必须包含 enc")
    return names


def valid_seconds(value: object) -> bool:
    """只接受计划已有范围 (0, 2³¹] 内的数值秒；布尔值和非有限数均无效。"""
    return type(value) in (int, float) and 0 < value <= 2**31


def _unique_fields(pairs: list[tuple[str, object]]) -> dict[str, object]:
    """JSON 解码时保留重复键的证据，避免相同字段悄悄覆盖原定的停车或占空比。"""
    fields = dict(pairs)
    if len(fields) != len(pairs):
        raise ValueError("测试计划含重复字段")
    return fields


def load_plan(path: Path) -> list[Step]:
    """在打开无线串口前读取 UTF-8 JSON，校验全部步骤；路径、语法或字段错误不产生动作。"""
    raw = json.loads(Path(path).read_text(encoding="utf-8-sig"), object_pairs_hook=_unique_fields)
    if not isinstance(raw, list) or not raw:
        raise ValueError("测试计划需要非空 JSON 数组")
    steps: list[Step] = []
    for index, entry in enumerate(raw, 1):
        # 每步只有一个操作，拼错字段或出现未识别的单位时拒绝整份计划。
        if not isinstance(entry, dict):
            raise ValueError(f"第 {index} 步需要 JSON 对象")
        operations = entry.keys() - {"streams"}
        try:
            if operations == {"wheels"}:
                args = entry["wheels"]
                if (isinstance(args, list) and len(args) == 3 and all(type(x) is int for x in args)
                        and valid_wheels(*args)):
                    streams = parse_streams(entry.get("streams", WHEEL_STREAMS), motion=True)
                    steps.append(WheelStep(*args, streams))
                    continue
            elif operations == {"capture_s"} and valid_seconds(entry["capture_s"]):
                streams = parse_streams(entry.get("streams", INERTIAL_STREAMS), motion=False)
                steps.append(CaptureStep(float(entry["capture_s"]), streams))
                continue
            elif entry.keys() == {"monitor_s"} and valid_seconds(entry["monitor_s"]):
                steps.append(float(entry["monitor_s"]))
                continue
        except ValueError as exc:
            raise ValueError(f"第 {index} 步无效：{exc}") from exc
        raise ValueError(f"第 {index} 步无效，请核对 wheels、capture_s 或 monitor_s 的字段和单位")
    return steps


def run_plan(link: Link, steps: list[Step]) -> bool:
    """按序执行已校验步骤；运动步骤依赖方向、采集和停稳验收，失败立即返回 False。"""
    for index, step in enumerate(steps, 1):
        print(f"step {index}/{len(steps)}: {step}", flush=True)
        # 监视复用已有订阅与模式保护；运动复用单段有期限的无线接口。
        if isinstance(step, WheelStep):
            passed = run_wheels(link, step.left, step.right, step.duration_ms, require_streams=step.streams)
        elif isinstance(step, CaptureStep):
            passed = run_capture(link, step.seconds, step.streams)
        else:
            passed = run_all(link, step)
        if not passed:
            print(f"plan stopped at step {index}", flush=True)
            return False
    return True
