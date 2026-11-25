"""field5 前向直行近障离线候选。输入约定与数据依据见 Docs/tests/sensor-calibration-offline.md。"""
import argparse
import ast
from collections.abc import Iterator
from dataclasses import dataclass
from pathlib import Path


def ground_grids(path: Path) -> Iterator[tuple[int, ...]]:
    """按原日志顺序读出完整 8×8，单位 mm。只接受逐点记录，损坏帧报错。"""
    lines = path.read_text(encoding="utf-8").splitlines()
    for i, line in enumerate(lines):
        if line.startswith("tof ") and " mm=((" in line:
            rows = ast.literal_eval(line.split(" mm=", 1)[1])
        elif line.startswith("tof ") and line.endswith(" mm:"):
            rows = [list(map(int, row.split())) for row in lines[i + 1:i + 9]]
        else:
            continue
        if len(rows) != 8 or any(len(row) != 8 for row in rows):
            raise ValueError(f"{path}:{i + 1} 点阵不完整")
        yield tuple(v for row in rows for v in row)


def near_rows(mm: tuple[int, ...]) -> tuple[int, ...]:
    """返回线序各行中 20..200 mm 的点数，保留固定 64 点分母，0/4000 无效。"""
    if len(mm) != 64:
        raise ValueError("需要完整 8×8 点阵")
    return tuple(sum(20 <= v <= 200 for v in mm[i:i + 8]) for i in range(0, 64, 8))


def wide(rows: tuple[int, ...]) -> bool:
    """空间候选须覆盖至少 40 点，且前四行至少三行各覆盖六列。行序待挡板实测。"""
    return sum(rows) >= 40 and sum(count >= 6 for count in rows[:4]) >= 3


@dataclass(frozen=True)
class Grid:
    """一次完整读数。seq 为主控 uint32 读取序号，us 为同一主控时基展开后的微秒。"""
    seq: int
    us: int
    mm: tuple[int, ...]


class FrontGuardReplay:
    """每轮新建一个实例。只接受按时间排序的主控观测，返回锁存的模拟停车请求。"""

    def __init__(self) -> None:
        """清空本轮停车状态和上一张合格点阵。"""
        self.stopped = False
        self.previous: Grid | None = None
        self.leg: int | None = None

    def observe(self, *, forward_leg: int | None, leg_start_us: int, now_us: int,
                grid: Grid | None, imu_us: int | None,
                acc_mg: tuple[int, int, int] | None) -> bool:
        """仅 field5 正向驱动时传当前段号，其余传 None。缺失/离线观测传 None。

        按每次点阵读取及门禁失效事件调用。now、段起点、读帧与姿态均为同一轮展开的 MCU 微秒。
        field5_plan 的第 0/2/4/6/8 段正向驱动时才允许确认。acc_mg 是 BMI 原装车 XYZ。
        姿态与点阵按采集时刻配对；PC 接收时间不能替代 MCU 时标。
        """
        if self.stopped:
            return True
        if forward_leg != self.leg:
            self.previous = None
            self.leg = forward_leg
        # 暂定年龄、配对与水平姿态窗；平放实测 Z 约 −1007 mg。缺样会打断确认。
        if (forward_leg not in (0, 2, 4, 6, 8) or grid is None or imu_us is None or acc_mg is None
                or not leg_start_us <= grid.us <= now_us or now_us - grid.us > 100_000
                or not 0 <= now_us - imu_us <= 20_000 or abs(grid.us - imu_us) > 20_000
                or abs(acc_mg[0]) > 150 or abs(acc_mg[1]) > 150
                or not -1150 <= acc_mg[2] <= -850 or not wide(near_rows(grid.mm))):
            self.previous = None
            return False
        # 控制轮询同一次读取不计数。约 15 Hz 的相邻两读还须图像变化，排除缓存重读。
        previous = self.previous
        if previous is not None and grid.seq == previous.seq:
            return False
        if (previous is not None and (grid.seq - previous.seq) % (1 << 32) == 1
                and 40_000 <= grid.us - previous.us <= 100_000 and grid.mm != previous.mm):
            self.stopped = True
        self.previous = grid
        return self.stopped


def main() -> None:
    """打印每份历史文本的空间覆盖与命中数；这些文本不足以重建同步主控时序。"""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("logs", type=Path, nargs="+")
    for path in parser.parse_args().logs:
        counts = [near_rows(mm) for mm in ground_grids(path)]
        if not counts:
            parser.error(f"{path} 未找到逐点保存的完整矩阵")
        print(f"{path.name} frames={len(counts)} near={min(map(sum, counts))}..{max(map(sum, counts))}"
              f" first_four_max={max(sum(row[:4]) for row in counts)} wide={sum(map(wide, counts))}")


if __name__ == "__main__":
    main()
