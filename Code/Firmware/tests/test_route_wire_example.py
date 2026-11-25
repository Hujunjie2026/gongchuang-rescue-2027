"""nrf-link.md §3.2 的预置启停。用 PC 编码器生成请求，再交给主机编译的固件执行器。"""

import ctypes
import subprocess
import sys
from pathlib import Path

FW = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(FW.parent / "Tools"))
import nrf_msg as msg



def test_documented_preset(tmp_path: Path) -> None:
    """核对示例的两条 22 字节请求，并检查车端按该轮号启停内置路线。"""
    # 按文档行序取 START、STOP，两端任一处的字段或保留字节漂移都应使测试失败。
    spec = (FW.parents[1] / "Docs/protocols/nrf-link.md").read_text(encoding="utf-8")
    section = spec.split("### 3.2 ", 1)[1].split("\n## ", 1)[0]
    golden = [bytes.fromhex(line.split(maxsplit=1)[1]) for line in section.splitlines()
              if line.startswith("0x28 ")]
    run_id = 0x12345678
    requests = [msg.pack(msg.RUN_REQUEST, op, tag, run_id, 0, *bytes(12))
                for op, tag in ((msg.PRESET_START, 0xa7), (msg.PRESET_STOP, 0xa8))]
    assert requests == golden

    # 复用路线单元测试的 Flash 和电机替身；从固件公开入口读回状态。
    tests = FW / "tests"
    unity = tests / "vendor/unity"
    library = tmp_path / ("runner.dll" if sys.platform == "win32" else "runner.so")
    subprocess.run(["gcc", "-std=c11", "-shared", "-fPIC", "-o", str(library),
                    *[f"-I{p}" for p in (unity, FW / "app", FW / "devices", FW / "control")],
                    tests / "test_route_runner.c", unity / "unity.c", FW / "app/route_runner.c",
                    FW / "control/route_control.c", FW / "control/field5.c", FW / "control/route_feedback.c",
                    "-lm"], check=True)
    runner = ctypes.CDLL(str(library))
    runner.route_runner_command.argtypes = [ctypes.c_char_p, ctypes.c_void_p, ctypes.c_uint32]
    runner.route_runner_command.restype = None
    runner.setUp()
    # 模拟请求入队时记录当前停车序号，沿用 START 的真实停车保护。
    runner.motor_stop_generation.restype = ctypes.c_uint32
    generation = runner.motor_stop_generation()
    reply = ctypes.create_string_buffer(22)
    for request, active in zip(requests, (True, False)):
        runner.route_runner_command(request, reply, generation)
        assert msg.unpack(msg.RUN_RESPONSE, reply.raw)[:4] == (request[0], request[1], run_id, 0)
        runner.route_runner_active.restype = ctypes.c_bool
        assert runner.route_runner_active() == active
