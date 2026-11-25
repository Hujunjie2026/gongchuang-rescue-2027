"""v0.5 的 PC 无线入口。用替身验证串口边界，避免调试工具恢复旧上行。"""
import importlib.util
import sys
from pathlib import Path
from unittest.mock import Mock

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import nrf_diag
import nrf_probe
import nrf_run
import nrf_term


def test_probe_rx_rejected_before_ports_open(monkeypatch: pytest.MonkeyPatch) -> None:
    """旧 T7 调用即使同时给出两个端口，也应在打开硬件前退出。"""
    monkeypatch.setattr(sys, "argv", ["probe", "--cli", "wired", "--radio", "bridge", "rx"])
    monkeypatch.setattr(nrf_probe, "open_port", lambda *_: pytest.fail("打开了串口"))
    with pytest.raises(SystemExit) as rejected:
        nrf_probe.main()
    assert rejected.value.code == 2


def test_downlink_probe_only_reads_bridge(monkeypatch: pytest.MonkeyPatch) -> None:
    """保留的 tx 实验由有线命令触发车端发包，PC 无线桥仅接收。"""
    cli, bridge = Mock(), Mock()
    bridge.read.return_value = b"sample"
    monkeypatch.setattr(nrf_probe, "cli_cmd", Mock(return_value=b"ok"))
    monkeypatch.setattr(nrf_probe.time, "sleep", lambda _: None)
    monkeypatch.setattr(nrf_probe, "open_port", lambda port, _: {"wired": cli, "bridge": bridge}[port])
    monkeypatch.setattr(sys, "argv", ["probe", "--cli", "wired", "--radio", "bridge", "tx"])
    nrf_probe.main()
    assert bridge.read.called
    bridge.write.assert_not_called()


def test_legacy_transmitters_outside_operator_imports() -> None:
    """正式模块只提供当前协议和本地文件处理，历史模拟器置于测试目录。"""
    assert not hasattr(nrf_probe, "probe_rx")
    assert not hasattr(nrf_diag, "run_diagnostics")
    assert all(not hasattr(nrf_run, name) for name in ("download", "preload_start", "start_field5"))
    assert all(importlib.util.find_spec(name) is None for name in ("nrf_jog", "nrf_plan", "nrf_inertial"))


def test_other_route_ops_rejected_before_io(monkeypatch: pytest.MonkeyPatch) -> None:
    """逐一检查其余 uint8 操作码，在访问串口或等待应答前拒绝。"""
    monkeypatch.setattr(nrf_term.threading.Thread, "start", lambda _: None)
    radio = Mock()
    link = nrf_term.Link(radio)
    for op in set(range(256)) - {8, 9}:
        with pytest.raises(ValueError):
            link.run_request(op, 1)
    radio.write.assert_not_called()
