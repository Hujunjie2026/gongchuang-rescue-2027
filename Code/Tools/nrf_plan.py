"""电脑端无线测试步骤。协议见 Docs/protocols/nrf-link.md，执行器边界沿用 nrf_jog。"""
from __future__ import annotations

import json
import math
from pathlib import Path
from typing import TYPE_CHECKING

from nrf_diag import run_all
from nrf_jog import run_wheels, valid_wheels

if TYPE_CHECKING:
    from nrf_term import Link

Step = tuple[int, int, int] | float  # 三元组是左右占空比‰、时长 ms；标量是监视秒数。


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
        if isinstance(entry, dict) and set(entry) == {"wheels"}:
            args = entry["wheels"]
            if (isinstance(args, list) and len(args) == 3 and all(type(x) is int for x in args)
                    and valid_wheels(*args)):
                steps.append((args[0], args[1], args[2]))
                continue
        if isinstance(entry, dict) and set(entry) == {"monitor_s"}:
            seconds = entry["monitor_s"]
            if type(seconds) in (int, float) and 0 < seconds <= 2**31 and math.isfinite(seconds):
                steps.append(float(seconds))
                continue
        raise ValueError(f"第 {index} 步无效，请核对 wheels 或 monitor_s 的字段和单位")
    return steps


def run_plan(link: Link, steps: list[Step]) -> bool:
    """按序执行已校验步骤；运动步骤依赖方向、采集和停稳验收，失败立即返回 False。"""
    for index, step in enumerate(steps, 1):
        print(f"step {index}/{len(steps)}: {step}", flush=True)
        # 监视复用已有订阅与模式保护；运动复用单段有期限的无线接口。
        passed = run_all(link, step) if isinstance(step, float) else run_wheels(link, *step)
        if not passed:
            print(f"plan stopped at step {index}", flush=True)
            return False
    return True
