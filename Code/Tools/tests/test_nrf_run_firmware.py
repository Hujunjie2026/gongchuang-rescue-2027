"""T7 跨语言验收。使用车端真实路线、TIM6、NOR 日志和 PC 上传/落盘代码，替换射频与传感器。"""
from __future__ import annotations

import csv
import ctypes
import math
import shutil
import subprocess
import sys
from pathlib import Path

import pytest

TOOLS = Path(__file__).resolve().parents[1]
FW = TOOLS.parent / "Firmware"
sys.path.insert(0, str(TOOLS))
import nrf_msg as msg
from legacy_radio import nrf_run as run


class FirmwareLink:
    """22 字节请求直接送入编译的车端处理器，允许在某个下载偏移注入断链。"""

    def __init__(self, lib: ctypes.CDLL) -> None:
        self.lib = lib
        self.tag = 0
        self.cut_at: int | None = None

    def run_request(self, op: int, run_id: int, arg: int = 0, body: bytes = b"") -> tuple[int, bytes]:
        """透传并核对实际回复的操作和 tag，线路字段与串口工具相同。"""
        if op == run.READ and self.cut_at is not None and arg >= self.cut_at:
            raise TimeoutError("模拟下载中断")
        self.tag = (self.tag + 1) % 256
        req = msg.pack(msg.RUN_REQUEST, op, self.tag, run_id, arg, *body.ljust(12, b"\0"))
        reply = ctypes.create_string_buffer(22)
        self.lib.route_runner_command(req, reply, self.lib.motor_stop_generation())
        ack, tag, actual, code, *data = msg.unpack(msg.RUN_RESPONSE, reply.raw)
        assert (ack, tag, code) == (op, self.tag, 0)
        return actual, bytes(data)


def build_lib(tmp_path: Path, *, radio: bool = False) -> ctypes.CDLL:
    """把实际控制器、马达限时和单槽存储连接至可注入反馈的主机测试边界。"""
    gcc = shutil.which("gcc")
    if not gcc:
        pytest.skip("跨语言联调需要项目主机测试使用的 gcc")
    tests = FW / "tests"
    unity = tests / "vendor/unity"
    libpath = tmp_path / ("route.dll" if sys.platform == "win32" else "route.so")
    includes = [tests / "motor_hal", tests, unity, FW / "app", FW / "devices", FW / "control"]
    sources = ["app/route_runner.c", "app/run_store.c", "control/route_control.c", "control/field5.c", "devices/motor.c",
               "control/route_feedback.c", "devices/motor_calc.c", "tests/test_run_store.c",
               "tests/route_host.c", "tests/sample_log_host/card.c", "tests/vendor/unity/unity.c"]
    if radio:
        # 仅存储模块编译真实 MCU 备份域分支；射频收件和电机执行代码与生产版本一致。
        includes += [tests / "watermark_host", tests / "sample_log_host", FW / "protocol",
                     FW / "safety", FW / "bsp",
                     FW / "Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS_V2", tests / "params_host"]
        obj = tmp_path / "run_store.o"
        subprocess.run([gcc, "-DSTM32F407xx", "-DRUN_STORE_LEGACY_FIXTURE", "-std=c11", "-fPIC",
                        *[f"-I{d}" for d in includes], "-c", str(FW / "app/run_store.c"),
                        "-o", str(obj)], check=True)
        sources.remove("app/run_store.c")
        sources += [obj, "tests/watermark_host/radio_host.c", "protocol/nrf_msg.c"]
    subprocess.run([gcc, "-DRUN_STORE_LEGACY_FIXTURE", "-shared", "-fPIC", "-std=c11", *[f"-I{d}" for d in includes],
                    *[str(FW / s) for s in sources], "-lm", "-o", str(libpath)], check=True)
    lib = ctypes.CDLL(str(libpath))
    lib.route_host_tick.argtypes = [ctypes.c_uint32, ctypes.c_int16]
    lib.route_runner_command.argtypes = [ctypes.c_char_p, ctypes.c_void_p, ctypes.c_uint32]
    lib.setUp()
    lib.route_host_start()
    return lib


@pytest.fixture
def lib(tmp_path: Path) -> ctypes.CDLL:
    """旧路线虚拟板，每个测试单独启动。"""
    return build_lib(tmp_path)


@pytest.mark.parametrize(("target", "occupied"), [(0, False), (11, False), (12, False),
                                                   (11, True), (12, True)])
def test_radio_stop_and_reset_during_start(tmp_path: Path, target: int, occupied: bool) -> None:
    """A 正在运行，B 在途。停车返回即取备份域快照，复位后只保留四个 BKP 字。"""
    def bind_radio(board: ctypes.CDLL) -> None:
        """为 C99 bool 和缓冲区声明 ABI，避免依赖宿主调用约定的返回寄存器高位。"""
        board.motor_route_owned.restype = ctypes.c_bool
        board.route_test_key_stop.argtypes = [ctypes.c_bool]
        board.host_receive.argtypes = [ctypes.c_char_p, ctypes.c_void_p]
        board.host_reply.argtypes = [ctypes.c_void_p]
        board.run_store_watermark.restype = ctypes.c_uint32

    board = build_lib(tmp_path, radio=True)
    bind_radio(board)
    board.route_test_key_stop(False)
    out = ctypes.create_string_buffer(22)

    def request(op: int, tag: int, rid: int) -> bytes:
        """构造当前固件的完整请求。"""
        return msg.pack(msg.RUN_REQUEST, op, tag, rid, 0, *bytes(12))

    start_a, start_b = request(8, 1, 11), request(8, 2, 12)
    assert board.host_receive(start_a, out) == 0
    board.host_service()
    assert board.host_reply(out) and out.raw[:7] == start_a[:6] + b"\0"
    for ms in range(0, 150, 10):
        board.route_host_tick(ms, 1000)
    assert board.host_phase() == 3
    assert board.host_receive(start_b, out) == 0
    stop = request(9, 3, target)
    if occupied:
        unrelated = request(9, 4, 40)
        assert board.host_receive(unrelated, out) == 0
        assert board.motor_route_owned()
        assert board.run_store_watermark() == 11
    assert board.host_receive(stop, out) == int(occupied)
    if occupied:
        assert out.raw[:7] == stop[:6] + b"\x01"
    assert bool(board.motor_route_owned()) == (target == 12)
    registers = ctypes.c_uint32 * 4
    saved = bytes(registers.in_dll(board, "host_rtc"))

    # 两笔回执可独立取回；STOP B 不影响 A，其他两种停车均已撤驱动。
    board.host_service()
    board.host_service()
    replies = set()
    while board.host_reply(out):
        replies.add(out.raw[:7])
    stop_result = unrelated[:6] + b"\x03" if occupied else stop[:6] + b"\0"
    assert replies == {stop_result, start_b[:6] + b"\x02"}
    # 旧回执已取走；匹配 STOP 的补发应保持相同停车结果。
    assert board.host_receive(stop, out) == 0
    board.host_service()
    assert board.host_reply(out) and out.raw[:7] == stop[:6] + b"\0"
    assert bool(board.motor_route_owned()) == (target == 12)

    # 加载一份全新的程序映像，RAM、水位、事务缓存、邮箱、已受理轮号均回到上电初值。
    image = Path(board._name)
    reboot = ctypes.CDLL(str(shutil.copyfile(image, image.with_stem("reboot"))))
    bind_radio(reboot)
    reboot.setUp()
    ctypes.memmove(ctypes.addressof(registers.in_dll(reboot, "host_rtc")), saved, len(saved))
    reboot.route_host_start()
    reboot.route_test_key_stop(False)
    assert reboot.run_store_watermark() == 12
    for packet in (start_b, request(8, 4, 12), request(8, 5, 13)):
        assert reboot.host_receive(packet, out) == 0
        reboot.host_service()
        assert reboot.host_reply(out)
        assert out.raw[:6] == packet[:6]
        assert out.raw[6] == (0 if packet[2] == 13 else 3)
        assert bool(reboot.motor_route_owned()) == (packet[2] == 13)


def test_disconnected_47s_to_durable_upload(tmp_path: Path, lib: ctypes.CDLL) -> None:
    """计划无线上传后 47 秒无上行，重启、下载中断再取，原件校验后检查车端回到空槽。"""
    link = FirmwareLink(lib)
    route = run.load_route(TOOLS / "plans/t7-route47.json")
    run_id = run.preload_start(link, route, None)
    # 注入理想航向，用来单独检验调度和交付；跑偏控制的非理想输入另有独立测试。
    start, elapsed, heading = 200, 0, 1000
    for baseline in range(start - 110, start, 10):
        lib.route_host_tick(baseline, heading)
    for step in route:
        _, _, ms, turn = run.STEP_DATA.unpack(step)
        for phase in range(0, ms, 10):
            yaw = heading + int(turn * phase / ms)
            lib.route_host_tick(start + elapsed, (yaw + 18000) % 36000 - 18000)
            elapsed += 10
        heading += turn
    lib.route_host_tick(start + elapsed, 1000)
    assert elapsed == 47000
    # 重启仅恢复日志。让下载断在第一个持久化批次之后，验证车上仍有完整一轮。
    lib.route_host_start()
    link.cut_at = run.BATCH + run.CHUNK
    with pytest.raises(TimeoutError):
        run.download(link, tmp_path, run_id)
    assert link.run_request(run.STATUS, 0)[1][0] == run.READY
    link.cut_at = None
    saved = run.download(link, tmp_path, run_id)
    assert saved.stat().st_size == 941 * 64
    with run.decode_csv(saved).open(encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    assert {int(row["step"]) for row in rows} == set(range(12))
    assert (rows[-1]["elapsed_ms"], rows[-1]["final"]) == ("47000", "1")
    assert (rows[-1]["actual_l"], rows[-1]["actual_r"]) == ("0", "0")
    lib.route_host_start()
    actual, body = link.run_request(run.STATUS, 0)
    assert (actual, body[0]) == (run_id, run.EMPTY)


@pytest.mark.parametrize("pivot_deadzone", [0, 75])
def test_field5_from_motor_registers(tmp_path: Path, lib: ctypes.CDLL, pivot_deadzone: int) -> None:
    """对实际 PWM 回授履带一阶模型，在不发送保活的情况下检查 5 m 路线和有界扫掠范围。"""
    link = FirmwareLink(lib)
    run_id = run.start_field5(link, None)
    lib.route_host_feedback.argtypes = [ctypes.c_uint32, ctypes.c_int16, ctypes.c_int32,
                                        ctypes.c_int32, ctypes.c_int32]
    timer = (ctypes.c_uint32 * 6).in_dll(lib, "motor_test_timer")
    vl = vr = a = b = yaw = 0.0
    x, y = 2.5, 0.0  # y 为轮轴相对初始轮轴的向内位移；车尾与虚拟边对齐。
    mm_per_count = math.pi * 60 / 64000
    for ms in range(0, 47130, 10):
        # ARR=999，比较值之差对应物理千分比。左、右轮分别假设 0.93、0.90 m/s 满量程。
        left, right = timer[5] - timer[4], timer[2] - timer[3]
        # 第二组假设对转低于 75‰ 时无有效牵引，覆盖 T7 的 70‰ 失转，实际死区仍待测。
        if left * right < 0 and max(abs(left), abs(right)) < pivot_deadzone:
            left = right = 0
        vl += (0.93 * left - vl) * 0.1
        vr += (0.90 * right - vr) * 0.1
        a += vr * 0.01 / mm_per_count
        b -= vl * 0.01 / mm_per_count
        # 0.40 m 为履带滑动的等效转向系数；0.10 s 为速度时常，均为仿真假设。
        rate = math.degrees((vl - vr) / 400)
        yaw += rate * 0.01
        x += (vl + vr) * 0.000005 * math.sin(math.radians(yaw))
        y += (vl + vr) * 0.000005 * math.cos(math.radians(yaw))
        assert 0.4 < x < 4.6 and -0.005 <= y < 4.6
        lib.route_host_feedback(ms, round((yaw + 180) % 360 * 100 - 18000),
                                round(rate * 1000), round(a), round(b))
    _, body = link.run_request(run.STATUS, 0)
    assert body[:2] == bytes((run.READY, 0)), (body, x, y, yaw)
    assert abs(x-2.5) < 0.18 and abs(y-1.2) < 0.18
    saved = run.download(link, tmp_path, run_id)
    with run.decode_csv(saved).open(encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    assert {int(row["step"]) for row in rows} == set(range(9))
    assert (rows[-1]["elapsed_ms"], rows[-1]["actual_l"], rows[-1]["actual_r"]) == ("47000", "0", "0")
