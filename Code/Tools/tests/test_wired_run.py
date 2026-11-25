"""USART1 文本 CLI ↔ PC 归档联调。使用真实 CLI、比赛锁与 NOR 存储，替换 RTOS 和串口。"""
from __future__ import annotations

import ctypes
import io
import json
from pathlib import Path
import shutil
import struct
import subprocess
import sys
import zlib

import pytest

TOOLS = Path(__file__).resolve().parents[1]
FW = TOOLS.parent / "Firmware"
sys.path.insert(0, str(TOOLS))
import wired_run as wired


# USART1 和 RTOS 邮箱改为同步调用。介质掉电后仍是同一片模拟 NOR。
HOST = r"""
#include "run_archive_cmd.h"
#include "archive_clock.h"
#include "route_test.h"
#include "match_lock.h"
#include "log.h"
#include "tf_archive.h"
#include "tf_volume_host.h"
#include "ff.h"
#include <stdio.h>
#include <stdarg.h>
static char response[LOG_LINE_MAX];
static bool active;
/* 此夹具替换 RTC 硬件，刻意从非整秒开始；线协议、封轮存储和 CRC 均用真实实现。 */
static uint64_t mono;
archive_clock_snapshot_t archive_clock_snapshot(void) {
    mono += 1750500;
    return (archive_clock_snapshot_t){mono, UINT64_C(1800000000000000) + mono, true};
}
cli_result_t archive_clock_cmd(int argc, char *argv[]) {
    if (argc != 5) return CLI_ERR_HANDLER;
    log_printf("ARC %s CLOCK %s %s\r\n", argv[2], argv[3], argv[4]);
    return CLI_OK;
}
void sample_host_reset_card(void) { tf_volume_reset(); }
void sample_log_idle_media(uint8_t state) { (void)state; }
/* 仅用于构造 >4 GiB 的稀疏逻辑测试向量，仍经真实 FatFs 访问内存盘。 */
bool host_file(const char *path, const char *data, unsigned size) {
    FIL f;
    UINT count;
    if (f_open(&f, path, FA_CREATE_ALWAYS | FA_WRITE) != FR_OK)
        return false;
    bool ok = f_write(&f, data, size, &count) == FR_OK && count == size;
    return f_close(&f) == FR_OK && ok;
}
/* 破坏轮清单两个元数据扇区的 CRC，卷目录和其他轮的数据维持可读。 */
bool damage_manifest(const char *path) {
    FIL f;
    if (f_open(&f, path, FA_READ | FA_WRITE) != FR_OK) return false;
    bool ok = true;
    for (unsigned index = 0; ok && index < 2; ++index) {
        FSIZE_t offset = 512 * index + 100;
        UINT count;
        unsigned char value;
        ok = f_lseek(&f, offset) == FR_OK && f_read(&f, &value, 1, &count) == FR_OK && count == 1;
        if (ok) {
            value ^= 1;
            ok = f_lseek(&f, offset) == FR_OK && f_write(&f, &value, 1, &count) == FR_OK && count == 1;
        }
    }
    return f_close(&f) == FR_OK && ok;
}
void host_active(int value) { active = value; }
bool route_runner_active(void) { return active; }
void route_runner_init(void) { run_store_init(); }
bool route_test_maintenance(archive_request_t *req) { run_archive_service(req); return true; }
int log_printf(const char *fmt, ...) {
    va_list args;
    va_start(args, fmt);
    int n = vsnprintf(response, sizeof response, fmt, args);
    va_end(args);
    return n;
}
static bool locked(int argc, char *const argv[], void *ctx) {
    return match_gate_cli(MODE_MATCH, argc, argv);
}
const char *dispatch(char *line) {
    const cli_cmd_t table[] = {{"archive", 2, 7, run_archive_cmd, ""}};
    response[0] = 0;
    cli_dispatch_gated(table, 1, line, locked, NULL);
    return response;
}
"""


@pytest.fixture(scope="module")
def library(tmp_path_factory: pytest.TempPathFactory) -> ctypes.CDLL:
    """主机 gcc 编译真正的协议、门禁、存储及项目的 NOR 替身。"""
    gcc = shutil.which("gcc")
    if not gcc:
        pytest.skip("主机 CLI 联调需要 gcc")
    target = tmp_path_factory.mktemp("wired") / ("wired.dll" if sys.platform == "win32" else "wired.so")
    dirs = ["app", "control", "protocol", "safety", "bsp", "devices", "tests", "tests/vendor/unity",
            "Middlewares/Third_Party/FatFs/src"]
    sources = ["app/run_archive_cmd.c", "protocol/cli.c", "safety/match_lock.c", "app/run_store.c",
               "tests/test_run_store.c", "tests/vendor/unity/unity.c", "app/tf_archive.c",
               "tests/tf_volume_host.c", "Middlewares/Third_Party/FatFs/src/ff.c"]
    subprocess.run([gcc, "-shared", "-fPIC", "-std=c11", "-DRUN_STORE_LEGACY_FIXTURE",
                    "-DTF_SEGMENT_FRAMES=4", *(f"-I{FW / d}" for d in dirs),
                    *(str(FW / s) for s in sources), "-x", "c", "-", "-o", str(target)],
                   input=HOST.encode(), check=True)
    lib = ctypes.CDLL(str(target))
    lib.dispatch.argtypes = [ctypes.c_void_p]
    lib.dispatch.restype = ctypes.c_char_p
    for name in ("run_store_init", "run_store_begin", "run_store_begin_samples",
                 "tf_archive_append", "tf_archive_finish", "run_store_append", "run_store_finish"):
        getattr(lib, name).restype = ctypes.c_bool
    return lib


class Cable:
    """模拟带提示符、旧回复、分段读取与可拔线的 USART1。"""

    def __init__(self, lib: ctypes.CDLL) -> None:
        self.lib = lib
        self.incoming: list[bytes] = []
        self.commands: list[list[str]] = []
        self.cut_offset: int | None = None
        self.lose_ack = False

    def write(self, line: bytes) -> int:
        """执行实际的比赛锁模式 CLI，可在发送或应答途中断开电缆。"""
        args = line.decode().split()
        self.commands.append(args)
        if args[1] == "EXPORT" and int(args[4], 16) == self.cut_offset:
            raise OSError("拔线")
        reply = self.lib.dispatch(ctypes.create_string_buffer(line.strip()))
        assert reply, f"命令未通过 CLI：{args}"
        if self.lose_ack and args[1] == "COMMIT":
            raise OSError("COMMIT 回包丢失")
        self.incoming.extend([b"boot\r\n", b"ARC oldtag STATUS\r\n", b"> " + reply[:5], reply[5:]])
        return len(line)

    def read_until(self, ending: bytes, limit: int) -> bytes:
        """按一次串口读超时返回局部回复。"""
        return self.incoming.pop(0)


@pytest.fixture
def cable(library: ctypes.CDLL) -> Cable:
    """各用例从空槽开始；用例内的重启保留 Flash。"""
    library.setUp()
    library.host_active(0)
    assert library.run_store_init()
    return Cable(library)


def seed(cable: Cable, data: bytes, run_id: int = 7, *, samples: bool = False, partial: bool = False) -> None:
    """在真实单槽存储中封存指定原始记录，便于与回读的全流独立比较。"""
    lib = cable.lib
    step = 248 if samples else 64
    assert len(data) % step == 0
    assert (lib.run_store_begin_samples if samples else lib.run_store_begin)(run_id)
    for pos in range(0, len(data), step):
        payload = data[pos:pos + step]
        assert lib.tf_archive_append(payload) if samples else lib.run_store_append(payload, step)
    if samples:
        assert lib.tf_archive_finish(int(partial))
        lib.run_store_tf_closed()
    else:
        assert lib.run_store_finish(partial)


def block(events: list[tuple[int, bytes]]) -> bytes:
    """独立按采集端约定构造带非零采集时刻及零填充的 SLG1 块。"""
    body = b"".join(struct.pack("<BBI", kind, len(data), 0xabcdef01) + data for kind, data in events)
    return (b"SLG1" + struct.pack("<H", len(body)) + body).ljust(248, b"\0")


def test_legacy_reconnect_and_lost_commit(cable: Cable, tmp_path: Path) -> None:
    """旧整轮：跨槽读取、拔线续传、落盘复验、删除回包丢失及重启重试。"""
    raw = bytes(range(256))
    seed(cable, raw)
    link = wired.Link(cable)
    assert link.status() == wired.Status(wired.READY, 7, len(raw), zlib.crc32(raw), False, 0, 1)
    assert not cable.lib.run_store_begin(8)
    cable.cut_offset = wired.CHUNK
    with pytest.raises(OSError, match="拔线"):
        wired.export(link, tmp_path)
    assert next(tmp_path.glob("*.part")).read_bytes() == raw[:wired.CHUNK]
    assert cable.lib.run_store_init()
    cable.cut_offset = None
    cable.commands.clear()
    dest = wired.export(link, tmp_path, 7)
    assert int(next(c[4] for c in cable.commands if c[1] == "EXPORT"), 16) == wired.CHUNK
    assert dest.read_bytes() == raw and link.status().state == wired.READY
    assert not any(c[1] == "COMMIT" for c in cable.commands)
    cable.lose_ack = True
    with pytest.raises(OSError, match="回包"):
        wired.commit(link, tmp_path, 7)
    assert cable.lib.run_store_init()
    cable.lose_ack = False
    assert link.status().state == wired.EMPTY
    with pytest.raises(wired.ArchiveError):
        link.request("COMMIT", 7, len(raw), zlib.crc32(raw) ^ 1, 1, 0)
    wired.commit(link, tmp_path, 7)
    seed(cable, raw, run_id=8)
    with pytest.raises(wired.ArchiveError):
        wired.commit(link, tmp_path, 7)
    assert link.status().id == 8
    with pytest.raises(wired.ArchiveError):
        link.request("COMMIT", 7, len(raw), zlib.crc32(raw), 1, 0)
    assert link.status().state == wired.READY


def test_slg1_export_and_partial_confirmation(cable: Cable, tmp_path: Path) -> None:
    """恢复尚未封尾的采集轮，保留两类数据及未来的未知 TLV。"""
    first = block([(3, bytes(range(128))), (9, bytes(range(64)))])
    second = block([(207, b"future")])
    assert cable.lib.run_store_begin_samples(12)
    # 四帧为测试分段上限。第五帧滚段前四帧已同步；末段未同步的尾帧允许掉电丢失。
    for record in (first, second, first, second, second):
        assert cable.lib.tf_archive_append(record)
    cable.lib.run_store_tf_closed()  # 模拟掉电丢失 BSS 中的写任务所有权，不调用 finish 或 f_close。
    assert cable.lib.run_store_init()
    link = wired.Link(cable)
    assert link.status().partial
    dest = wired.export(link, tmp_path)
    assert dest.read_bytes() == (first + second)*2
    receipt = json.loads(dest.with_suffix(".wired.json").read_bytes())
    assert receipt["flags"] == 8  # RUN_END_RECOVERED：未封轮时复位，不能推测为容量不足。
    assert [receipt[k] for k in ("sensor_events", "route_events", "unknown_events")] == [2, 2, 2]
    with pytest.raises(wired.ArchiveError, match="allow-partial"):
        wired.commit(link, tmp_path, 12)
    wired.commit(link, tmp_path, 12, allow_partial=True)
    assert link.status().state == wired.EMPTY


def test_live_gate_and_wrong_identity(cable: Cable) -> None:
    """KEY0 锁存后可在停车时维护；活动路线或任一错误身份字段均拒绝。"""
    raw = bytes(range(64))
    seed(cable, raw)
    link, crc = wired.Link(cable), zlib.crc32(raw)
    cable.lib.host_active(1)
    for op, args in (("STATUS", ()), ("EXPORT", (7, 0, 1, 1)), ("COMMIT", (7, 64, crc, 1, 0))):
        with pytest.raises(wired.ArchiveError, match="BUSY"):
            link.request(op, *args)
    cable.lib.host_active(0)
    for args in [(8, 64, crc), (7, 63, crc), (7, 64, crc ^ 1)]:
        with pytest.raises(wired.ArchiveError):
            link.request("COMMIT", *args, 1, 0)
    for args in [(7, 63, 2), (7, 0, 0), (7, 0, 257), (8, 0, 1)]:
        with pytest.raises(wired.ArchiveError):
            link.request("EXPORT", *args, 1)
    assert link.read(7, 0, 64, 1) == raw


@pytest.mark.parametrize("damage", ["raw", "receipt", "fsync"])
def test_disk_failure_never_commits(cable: Cable, tmp_path: Path, monkeypatch: pytest.MonkeyPatch,
                                    damage: str) -> None:
    """PC 文件冲突、回执错配与同步失败都必须留住车载原件。"""
    seed(cable, bytes(64))
    link = wired.Link(cable)
    dest = wired.export(link, tmp_path)
    if damage == "raw":
        dest.write_bytes(bytes(63))
    elif damage == "receipt":
        dest.with_suffix(".wired.json").write_bytes(b"{}")
    else:
        def disk_full(fd: int) -> None:
            raise OSError("fsync")
        monkeypatch.setattr(wired.os, "fsync", disk_full)
    with pytest.raises((ValueError, KeyError, OSError)):
        wired.commit(link, tmp_path, 7)
    assert not any(c[1] == "COMMIT" for c in cable.commands)
    assert link.status().state == wired.READY


@pytest.mark.parametrize("raw", [
    block([(1, bytes(11))]), block([(9, bytes(64))]), block([(2, bytes(11))]),
    block([(1, bytes(11))])[:-1], b"SLG1\x01\x00".ljust(248, b"\0"),
    block([])[:-1] + b"!", b"SLG1\xff\xff".ljust(248, b"\0"),
])
def test_incomplete_slg1(raw: bytes) -> None:
    """格式错误和完整轮缺少任一类别都不能生成可提交的回执。"""
    with pytest.raises(wired.ArchiveError):
        wired.inventory(io.BytesIO(raw), partial=False)


def test_valid_crc_invalid_archive_keeps_slot(cable: Cable, tmp_path: Path) -> None:
    """即使 CRC 相符，完整 SLG1 轮缺少路线类别时仍保留 PC 原件和车载槽。"""
    raw = block([(7, bytes(8))])
    seed(cable, raw, samples=True)
    link = wired.Link(cable)
    with pytest.raises(wired.ArchiveError, match="缺少"):
        wired.export(link, tmp_path)
    assert (tmp_path / "tf-run-00000007.bin").read_bytes() == raw
    assert not list(tmp_path.glob("*.wired.json"))
    with pytest.raises(FileNotFoundError):
        wired.commit(link, tmp_path, 7)
    assert link.status().state == wired.READY


def test_opaque_future_layout() -> None:
    """未来布局允许非 64 和非 248 字节长度。"""
    assert wired.inventory(io.BytesIO(b"SLG2future"), False) == {"format": "opaque"}


def route_event(final: bool, version: int = 1, duty: int = 0) -> tuple[int, bytes]:
    """构造与 route_runner.record 对应的独立 v1 路线事件向量。"""
    data = bytearray(64)
    struct.pack_into("<BH", data, 5, 8 if final else 0, version)
    struct.pack_into("<h", data, 60, duty)
    return 9, bytes(data)


@pytest.mark.parametrize("events", [
    [route_event(False)], [route_event(True, version=2)], [route_event(True, duty=1)],
    [route_event(True), route_event(False)], [route_event(True), route_event(True)],
])
def test_full_slg1_requires_valid_final(events: list[tuple[int, bytes]], cable: Cable, tmp_path: Path) -> None:
    """有编码器且总 CRC 正确也不够；末拍缺失、版本错、有输出或后续还有路线均保留车端原件。"""
    seed(cable, block([*events, (7, bytes(8))]), samples=True)
    link = wired.Link(cable)
    with pytest.raises(wired.ArchiveError):
        wired.export(link, tmp_path)
    assert not list(tmp_path.glob("*.wired.json")) and link.status().state == wired.READY


def test_status_alone_cannot_delete(cable: Cable, tmp_path: Path) -> None:
    """匹配 STATUS 的介质和三元组仍不能删除；正确尾拍后的传感器事件允许保留。"""
    raw = block([route_event(False), route_event(True), (7, bytes(8))])
    seed(cable, raw, samples=True)
    link = wired.Link(cable)
    info = link.status()
    identity = (info.id, info.size, info.crc, info.medium)
    for args in (identity, (*identity, info.crc)):
        with pytest.raises(wired.ArchiveError):
            link.request("COMMIT", *args)
    assert link.status() == info
    assert wired.export(link, tmp_path).read_bytes() == raw
    assert cable.lib.run_store_init()
    wired.commit(link, tmp_path, 7)
    assert link.status().state == wired.EMPTY


def test_same_tuple_on_two_media(cable: Cable, tmp_path: Path) -> None:
    """两介质持相同原件时，NOR 回包丢失后的重试只核对 NOR 回执，TF 原件依旧可读。"""
    sensor = block([(7, bytes(8))])
    raw = sensor * 7 + block([route_event(True)])
    seed(cable, raw, samples=True)
    seed(cable, raw)
    link = wired.Link(cable)
    nor = wired.export(link, tmp_path)
    proof = wired.content_check(io.BytesIO(raw), len(raw))
    with pytest.raises(wired.ArchiveError, match="VERIFY"):
        link.request("COMMIT", 7, len(raw), zlib.crc32(raw), 2, proof ^ 1)
    wired.commit(link, tmp_path, 7)
    assert link.status().medium == 2
    wired.commit(link, tmp_path, 7)
    tf = wired.export(link, tmp_path)
    assert nor != tf and nor.read_bytes() == tf.read_bytes() == raw
    with pytest.raises(wired.ArchiveError, match="medium"):
        wired.commit(link, tmp_path, 7)
    wired.commit(link, tmp_path, 7, source="tf")
    assert link.status().state == wired.EMPTY


def test_two_tf_archives_and_selective_delete(cable: Cable, tmp_path: Path) -> None:
    """先后开两轮，重挂后分别查起止及大小，通过真实串口协议导出旧轮再删除。"""
    link = wired.Link(cable)
    for run_id in (31, 32):
        raw = block([route_event(True), (7, bytes([run_id]) * 8)])
        seed(cable, raw, run_id=run_id, samples=True)
    assert cable.lib.run_store_init()
    rows = {status.id: (status, times) for status, times in link.runs()}
    assert set(rows) == {31, 32}
    older, times = rows[31]
    assert older.size == 248 and times["duration_ms"] == 1750
    assert times["start_unix_ms"] < times["stop_unix_ms"]
    assert link.info(31, 2) == rows[31]
    dest = wired.export(link, tmp_path / "tf-run-0000001f", 31)
    assert dest.read_bytes() == block([route_event(True), (7, bytes([31]) * 8)])
    assert all(cmd[1] != "COMMIT" for cmd in cable.commands)
    wired.commit(link, tmp_path, 31, source="tf")
    assert [info.id for info, _ in link.runs()] == [32]
    assert link.info(32) == rows[32]


def test_default_com3_closed_control_lines(cable: Cable, monkeypatch: pytest.MonkeyPatch,
                                          capsys: pytest.CaptureFixture) -> None:
    """从命令行入口走到真正的 open_port，记录 open 当时的线路电平，全程使用替身。"""
    class Port(Cable):
        def open(self) -> None:
            assert (self.port, self.baudrate, self.dtr, self.rts) == ("COM3", 115200, False, False)

        def __enter__(self) -> Port:
            return self

        def __exit__(self, *args: object) -> None:
            pass

    port = Port(cable.lib)
    monkeypatch.setattr(wired.serial, "Serial", lambda: port)
    monkeypatch.setattr(sys, "argv", ["wired_run.py", "status"])
    assert wired.main() == 0
    assert "EMPTY id=0x00000000" in capsys.readouterr().out
    assert [cmd[1] for cmd in port.commands] == ["STATUS"]


def test_status_flags_on_old_and_new_replies(monkeypatch: pytest.MonkeyPatch, cable: Cable) -> None:
    """旧版回复缺少标志时保留未知；新版完整保留截断原因和未来标志位。"""
    link = wired.Link(cable)
    fields = ["2", "00000007", "00000000", "00000000", "1"]
    monkeypatch.setattr(link, "request", lambda *args: fields)
    assert link.status().flags is None
    fields.append("a4")
    assert link.status().flags == 0xa4
    fields[-1] = "104"
    with pytest.raises(wired.ArchiveError):
        link.status()


def test_clock_set_between_start_and_stop() -> None:
    """开轮时只有相对时标，封轮前接入 PC；用同一启动周期的 3.5 s 间隔还原开始 UTC。"""
    fields = ["00000019", "02", "00000000000000f8", "00000000", "00", "0b",
              *(f"{us:016x}" for us in (500, 3500500, 0, 1800000000000000))]
    _, times = wired.Link._description(fields)
    assert times["start_unix_ms"] == 1799999996500
    assert times["duration_ms"] == 3500
    fields[5] = "01"
    _, unknown = wired.Link._description(fields)
    assert unknown["start_unix_ms"] is None and unknown["duration_ms"] is None


def test_skip_one_bad_manifest_and_continue_to_next(cable: Cable, monkeypatch: pytest.MonkeyPatch) -> None:
    """SKIP 独立携带游标及故障轮号；仍列出下一轮，下一次扫描重新判定。"""
    link = wired.Link(cable)
    fields = ["00000002", "02", "00000000000000f8", "00000000", "00", "00", *(["0" * 16] * 4)]
    replies = iter([["SKIP", "00000004", "00000001"], ["00000005", *fields], [], []])
    cursors: list[int] = []
    def next_reply(op: str, cursor: int) -> list[str]:
        assert op == "NEXT"
        cursors.append(cursor)
        return next(replies)
    monkeypatch.setattr(link, "request", next_reply)
    assert [status.id for status, _ in link.runs()] == [2]
    assert link.skipped_ids == [1] and cursors == [0, 4, 5]
    assert list(link.runs()) == [] and not link.skipped_ids


def test_damaged_manifest_on_real_wire(cable: Cable, tmp_path: Path) -> None:
    """在真实 FAT32 目录中损坏首轮的双槽清单，sync 必须报告并导出两份健康原件。"""
    from wired_catalog import sync_runs
    raw = block([route_event(True), (7, bytes(8))])
    for run_id in (1, 2, 3):
        seed(cable, raw, run_id, samples=True)
    assert cable.lib.damage_manifest(b"0:/GCARCH1/00000001/RUN.MF")
    link = wired.Link(cable)
    assert not sync_runs(link, tmp_path, {})
    assert link.skipped_ids == [1]
    assert sorted(p.read_bytes() for p in tmp_path.glob("*/*.bin")) == [raw, raw]
    assert {p.parent.name for p in tmp_path.glob("*/summary.json")} == {"tf-run-00000002", "tf-run-00000003"}
    assert all(cmd[1] != "COMMIT" for cmd in cable.commands)


def test_large_tf_offset_on_real_cli(cable: Cable) -> None:
    """向真实 FAT32 植入高偏移末段向量，覆盖 PC、固件 CLI 到段内定位的 64 位运算。"""
    lib = cable.lib
    assert lib.tf_archive_begin(17) and lib.tf_archive_finish(0)
    span = 4 * 248  # 主机编译参数 TF_SEGMENT_FRAMES=4。
    index = (1 << 32) // span + 1
    offset = index * span
    raw = bytes(range(248))
    # 双槽只植入一个通过 CRC 的 READY 头；未分配数 GiB 前缀，专测随机读与截断提交。
    size = offset + len(raw)
    head = struct.pack("<8s6IQ", b"GCARCH01", 4, 3, 17, index+1, 0xabcdef01, 0, size)
    catalog = (head + struct.pack("<I", zlib.crc32(head))).ljust(1024, b"\0")
    seg = struct.pack("<8sIII", b"GCSEG001", 17, index, 4)
    prefix = (seg + struct.pack("<I", zlib.crc32(seg))).ljust(512, b"\0")
    frame = raw + struct.pack("<I", 0)
    checksum = zlib.crc32(struct.pack("<II", 17, index) + frame)
    data = prefix + frame + struct.pack("<I", checksum)
    assert lib.host_file(b"0:/GCARCH1/STATE.BIN", catalog, len(catalog))
    assert lib.host_file(f"0:/GCARCH1/00000011/{index:08X}.SEG".encode(), data, len(data))
    assert lib.run_store_refresh()
    link = wired.Link(cable)
    assert link.status().size == size
    assert link.read(17, offset+201, 47, 2) == raw[201:]
    with pytest.raises(wired.ArchiveError):
        link.request("COMMIT", 17, size & 0xffffffff, 0xabcdef01, 2, 0)
    assert link.status().size == size


def test_slow_erase_is_one_commit(cable: Cable, tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """模拟擦除耗时 180 秒，PC 在同一 COMMIT 等待窗口内接回执，期间不重发命令。"""
    seed(cable, bytes(64))
    link = wired.Link(cable)
    wired.export(link, tmp_path)
    now = 0.0
    read = cable.read_until

    def delayed(ending: bytes, limit: int) -> bytes:
        nonlocal now
        if cable.commands[-1][1] == "COMMIT" and now < 180:
            now += 10
            return b""
        return read(ending, limit)

    monkeypatch.setattr(wired.time, "monotonic", lambda: now)
    monkeypatch.setattr(cable, "read_until", delayed)
    wired.commit(link, tmp_path, 7)
    assert now == 180
    assert sum(c[1] == "COMMIT" for c in cable.commands) == 1
