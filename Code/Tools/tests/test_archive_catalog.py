"""PC 每轮摘要回归，依据 run_store.h 和用户给定的 UTC+8、掉电恢复与目录约定。"""
import json
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from archive_catalog import build_run_summary, format_run_line, iter_run_summaries, main, write_run_summary


def test_beijing_midnight_and_duration() -> None:
    """2024 元旦 UTC 16 时对应北京次日零时；保留毫秒及原始字节数。"""
    summary = build_run_summary(run_id=15, medium=2, size_bytes=1536, partial=False, flags=0,
                                start_unix_ms=1704124799999, stop_unix_ms=1704124801001)
    assert summary["display"]["start"] == "2024-01-01T23:59:59.999+08:00"
    assert summary["display"]["stop"] == "2024-01-02T00:00:01.001+08:00"
    assert summary["duration_ms"] == 1002
    assert summary["display"]["duration"] == "00:00:01.002"
    assert summary["display"]["size"] == "1.50 KiB（1536 B）"
    line = format_run_line(json.loads(json.dumps(summary)))
    assert "0000000F" in line and all(value in line for value in summary["display"].values())


def test_unknown_zero_and_mixed_clocks() -> None:
    """未报告的时刻保持未知，零毫秒有效，不跨时钟来源求差。"""
    unknown = build_run_summary(run_id=1, size_bytes=0, partial=True)
    assert unknown["display"]["start"] == unknown["display"]["stop"] == unknown["display"]["duration"] == "未知"
    assert unknown["display"]["size"] == "0 B"
    assert "结束标志未知" in unknown["display"]["end"]
    assert unknown["start_unix_ms"] is None and unknown["stop_unix_ms"] is None
    mixed = build_run_summary(run_id=1, size_bytes=1, partial=True, start_uptime_ms=0, stop_unix_ms=0)
    assert mixed["display"]["start"] == "主控启动后 +00:00:00.000"
    assert mixed["display"]["stop"] == "1970-01-01T08:00:00.000+08:00"
    assert mixed["duration_ms"] is None


def test_uptime_only_and_clock_regression() -> None:
    """只凭同一启动的相对时间可给出时长；回绕或倒退时保留未知。"""
    relative = build_run_summary(run_id=2, size_bytes=2, partial=False, flags=0,
                                 start_uptime_ms=0, stop_uptime_ms=90061001)
    assert relative["duration_ms"] == 90061001
    assert relative["display"]["stop"] == "主控启动后 +25:01:01.001"
    assert relative["display"]["duration"] == "25:01:01.001"
    backwards = build_run_summary(run_id=2, size_bytes=2, partial=False,
                                  start_uptime_ms=0xFFFFFFFE, stop_uptime_ms=2)
    assert backwards["duration_ms"] is None


def test_power_loss_stop_is_unknown_even_if_tail_has_a_time() -> None:
    """未封轮恢复只能证明前缀存在，不能把记录尾部或恢复时刻写成真正的停止。"""
    recovered = build_run_summary(run_id=3, size_bytes=1 << 32, partial=True, flags=0xAC,
                                  start_uptime_ms=123, stop_unix_ms=1704124801001,
                                  stop_uptime_ms=501, duration_ms=378)
    assert recovered["display"]["start"] == "主控启动后 +00:00:00.123"
    assert "未知" in recovered["display"]["stop"] and "掉电" in recovered["display"]["stop"]
    assert recovered["stop_unix_ms"] is recovered["stop_uptime_ms"] is recovered["duration_ms"] is None
    assert recovered["display"]["size"] == "4.00 GiB（4294967296 B）"
    for label in ("部分记录", "写入背压", "未封轮恢复", "介质读写错误", "未知位 0x80"):
        assert label in recovered["display"]["end"]


def test_stop_and_full_flags_do_not_invent_a_time() -> None:
    """STOP、提前结束和卡满按位保留，显式的真实时长可独立于绝对时刻。"""
    summary = build_run_summary(run_id=3, size_bytes=1023, partial=True, flags=0x13, duration_ms=0)
    assert summary["display"]["stop"] == "未知" and summary["duration_ms"] == 0
    assert all(label in summary["display"]["end"] for label in ("提前结束", "介质已满", "收到停止请求"))


def test_independent_rounds_and_retry(tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    """两轮 TF 与同号 NOR 可共存；重试及列表保留每轮原件和回执。"""
    originals = {}
    for prefix, medium, run_id in (("tf-run", 2, 42), ("tf-run", 2, 43), ("run", 1, 42)):
        directory = tmp_path / f"{prefix}-{run_id:08x}"
        directory.mkdir()
        for name in ("source.bin", "source.wired.json"):
            path = directory / name
            originals[path] = f"{directory.name}/{name}".encode()
            path.write_bytes(originals[path])
        summary = build_run_summary(run_id=run_id, medium=medium, size_bytes=1024, partial=False)
        dest = write_run_summary(directory, summary)
        assert json.loads(dest.read_text("utf-8")) == summary
        assert write_run_summary(directory, summary) == dest
    assert [(s["medium"], s["run_id"]) for s in iter_run_summaries(tmp_path)] == [(1, 42), (2, 42), (2, 43)]
    assert main([str(tmp_path)]) == 0
    assert capsys.readouterr().out.splitlines() == [format_run_line(s) for s in iter_run_summaries(tmp_path)]
    assert all(path.read_bytes() == data for path, data in originals.items())


def test_mismatched_directory_and_conflicting_summary(tmp_path: Path) -> None:
    """不同轮或不同介质不能误写，同轮摘要有冲突时保留已发布版本。"""
    directory = tmp_path / "tf-run-0000000A"
    directory.mkdir()
    for run_id, medium in ((10, 1), (11, 2)):
        with pytest.raises(ValueError, match="目录与摘要"):
            write_run_summary(directory, build_run_summary(run_id=run_id, medium=medium, size_bytes=2, partial=True))
    summary = build_run_summary(run_id=10, medium=2, size_bytes=2, partial=True)
    path = write_run_summary(directory, summary)
    before = path.read_bytes()
    with pytest.raises(ValueError, match="已有摘要"):
        write_run_summary(directory, build_run_summary(run_id=10, medium=2, size_bytes=3, partial=True))
    assert path.read_bytes() == before and list(directory.iterdir()) == [path]


def test_catalog_diagnoses_bad_summary_and_lists_other_rounds(tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    """中断导出的空目录可跳过，坏摘要给出路径，其余有效轮仍在终端显示。"""
    bad = tmp_path / "run-00000001"
    bad.mkdir()
    (bad / "summary.json").write_text("{", encoding="utf-8")
    good = tmp_path / "tf-run-00000001"
    good.mkdir()
    write_run_summary(good, build_run_summary(run_id=1, medium=2, size_bytes=0, partial=True))
    (tmp_path / "tf-run-00000002").mkdir()
    assert main([str(tmp_path)]) == 1
    output = capsys.readouterr()
    assert bad.name in output.err and "TF 轮 00000001" in output.out
