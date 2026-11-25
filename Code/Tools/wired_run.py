"""COM3 单轮日志维护。status / export DIR 只读；commit DIR --run-id ID 复验后确认。

传输层不解释样本。原件 .bin 和 .wired.json 回执均落盘后，才可显式提交。
旧版及未知布局按原始字节保留。SLG1 块另核对事件边界并在回执中记录类别计数。
COMMIT 带原件三窗内容校验值，避免手工抄 STATUS 误删。拥有 COM3 读写权的程序可自行
取得这些字节；车端无法观察 PC 文件系统。标准客户端负责全流复读、尾拍验收和持久发布。
"""
from __future__ import annotations

import argparse
from dataclasses import asdict, dataclass, replace
import json
import os
from pathlib import Path
import re
import secrets
import sys
import tempfile
import time
from typing import BinaryIO

import serial

from nrf_run import _publish, _run_lock, _sync_directory, _verify  # 共用本地文件事务
from sample_decode import iter_events
from serial_term import DEFAULT_BAUD, open_port

CHUNK = 96  # run_archive_cmd.h；串口块可以跨任意样本或物理槽。
EMPTY, WRITING, READY, FAULT = range(4)  # run_store.h
MEDIA_NAMES = {0: "none", 1: "nor", 2: "tf"}
TF_STATES = ("unknown", "absent", "ready", "writing", "full", "io", "stopped",
             "read-only", "pending", "backpressure")  # sample_log.h
IO_WAIT_S = 3.0
ERASE_WAIT_S = 360.0  # W25Q16 至多 510 个扇区，每区驱动超时 500 ms，另留读回和调度时间。


class ArchiveError(ValueError):
    """命令、车端状态或本地原件校验失败。"""


@dataclass(frozen=True)
class Status:
    """介质快照；size 单位 B，crc 为有效字节流的 CRC32。"""

    state: int
    id: int
    size: int
    crc: int
    partial: bool
    flags: int | None = None  # 旧 STATUS 未携带截断原因。
    medium: int | None = None  # 1=旧 NOR，2=TF；早期有线固件只支持 NOR。


def word(token: str) -> int:
    """解析线路上的八位十六进制 uint32；拒绝截断和带符号字段。"""
    if not re.fullmatch(r"[0-9a-fA-F]{8}", token):
        raise ArchiveError(f"无效的 uint32 字段 {token!r}")
    return int(token, 16)


def extent(token: str) -> int:
    """老 NOR 固件使用 8 位、新固件使用 16 位十六进制字节偏移与长度。"""
    if len(token) == 8:
        return word(token)
    if not re.fullmatch(r"[0-9a-fA-F]{16}", token):
        raise ArchiveError(f"无效的字节数 {token!r}")
    return int(token, 16)


class Link:
    """单个 USART1 会话，按随机标签匹配整行回复。仅串口超时可重试。"""

    def __init__(self, port: serial.Serial) -> None:
        """借用已禁用 DTR/RTS 的串口，读超时由 serial_term.open_port 设置。"""
        self.port = port
        self.tf_state: int | None = None

    def request(self, op: str, *args: int) -> list[str]:
        """发一次命令并等候对应回复；普通查询短重试，COMMIT 超时交给调用者恢复。"""
        for _ in range(1 if op == "COMMIT" else 3):
            tag = secrets.token_hex(4)
            values = [f"{v:08x}" for v in args]
            if len(args) >= 4 and op in ("COMMIT", "EXPORT"):
                values[1] = f"{args[1]:016x}"
            line = " ".join(["archive", op, tag, *values])
            # 从命令名开始写，避免单独发回车执行上次终端留下的半行。
            # 若与残行相接，本次匹配不到标签；下一次只读请求从新行恢复。
            self.port.write((line + "\r\n").encode("ascii"))
            deadline = time.monotonic() + (ERASE_WAIT_S if op == "COMMIT" else IO_WAIT_S)
            pending = bytearray()
            while time.monotonic() < deadline:
                pending.extend(self.port.read_until(b"\n", 512))
                if not pending.endswith(b"\n"):
                    if len(pending) > 512:
                        pending.clear()
                    continue
                # CLI 提示符可能紧贴回复或启动日志；仅识别完整且标签匹配的一行。
                reply = bytes(pending).strip().removeprefix(b"> ").split()
                pending.clear()
                if reply[:3] == [b"denied:", b"match", b"mode"]:
                    raise ArchiveError("比赛模式锁已拒绝有线维护")
                if reply[:2] != [b"ARC", tag.encode("ascii")]:
                    continue
                values = [field.decode("ascii") for field in reply[2:]]
                if values[:1] != [op]:
                    raise ArchiveError(f"{op} 请求失败：{' '.join(values)}")
                return values[1:]
        raise TimeoutError(f"{op} 等待超时，可重连后重试同一轮")

    def status(self) -> Status:
        """取得车端快照，不修改介质。"""
        state, run_id, size, crc, partial, *tail = self.request("STATUS")
        if state not in ("0", "1", "2", "3") or partial not in ("0", "1"):
            raise ArchiveError("STATUS 状态值无效")
        if len(tail) > 3 or any(not re.fullmatch(r"[0-9a-fA-F]{2}", v) for v in tail):
            raise ArchiveError("STATUS 归档标志无效")
        medium = int(tail[1], 16) if len(tail) >= 2 else None
        self.tf_state = int(tail[2], 16) if len(tail) == 3 else None
        if medium is not None and (medium not in (0, 1, 2) or (state == "2" and medium == 0)):
            raise ArchiveError("STATUS 介质无效")
        return Status(int(state), word(run_id), extent(size), word(crc), partial == "1",
                      int(tail[0], 16) if tail else None, medium)

    def read(self, run_id: int, offset: int, size: int, medium: int | None = None) -> bytes:
        """读取指定轮连续 size=1..96 B，同时核对偏移、轮号与实际长度。"""
        args = () if medium is None else (medium,)
        actual, position, data = self.request("EXPORT", run_id, offset, size, *args)
        if (word(actual), extent(position)) != (run_id, offset) or len(data) != 2 * size:
            raise ArchiveError("EXPORT 回复的轮号、偏移或长度不符")
        return bytes.fromhex(data)


def inventory(raw: BinaryIO, partial: bool) -> dict:
    """从头验证 SLG1 有效区和零填充；整轮须兼有传感器与路线记录，未知类型按长度跳过。"""
    raw.seek(0)
    if raw.read(4) != b"SLG1":
        return {"format": "opaque"}
    raw.seek(0)
    sensors = routes = unknown = 0
    final = False
    try:
        for kind, _, payload in iter_events(raw):
            if kind == 9:
                routes += 1
                if not partial:
                    # route_runner.record：版本 u16LE，flags 位 3 是 final，末尾双轮已撤输出。
                    if final or int.from_bytes(payload[6:8], "little") != 1 or payload[5] & 0xf0:
                        raise ValueError("路线版本、标志或 final 顺序错误")
                    final = bool(payload[5] & 8)
                    if final and any(payload[60:64]):
                        raise ValueError("final 路线事件仍有驱动输出")
            elif 1 <= kind <= 8 or kind == 10:
                sensors += 1
            else:
                unknown += 1
    except ValueError as exc:
        raise ArchiveError(str(exc)) from exc
    if not partial and (not sensors or not routes):
        raise ArchiveError("完整 SLG1 轮缺少路线或传感器事件")
    if not partial and not final:
        raise ArchiveError("完整 SLG1 轮的最后一条路线事件缺少 final")
    return {"format": "SLG1", "sensor_events": sensors, "route_events": routes, "unknown_events": unknown}


def receipt_bytes(dest: Path, info: Status) -> bytes:
    """同步并从正式原件重新计算长度、CRC 与事件清单，生成可复验的回执。"""
    with dest.open("r+b") as raw:
        os.fsync(raw.fileno())
        if not _verify(raw, info.size, info.crc):
            raise ArchiveError(f"原件大小或 CRC32 不符，保留同名文件 {dest}")
        layout = inventory(raw, info.partial)
    meta = asdict(info)
    if info.medium is None:
        del meta["medium"]
    if info.flags is None:
        del meta["flags"]
    return (json.dumps({**meta, **layout}, sort_keys=True) + "\n").encode("ascii")


def verify_receipt(path: Path, expected: bytes) -> None:
    """同步正式回执并逐字节读回确认；冲突文件留给操作者检查。"""
    with path.open("r+b") as saved:
        os.fsync(saved.fileno())
        if saved.read() != expected:
            raise ArchiveError(f"本地回执与原件不符 {path}")
    _sync_directory(path.parent)


def content_check(raw: BinaryIO, size: int) -> int:
    """按首、中、尾三个最多 96 B 窗口计算 FNV-1a/32，防止仅抄 STATUS 便删除。

    全文件 CRC 和落盘由 PC 验收。有串口读写权限的调用方可自行读取窗口并计算此值。
    """
    length = min(size, CHUNK)
    span = size - length
    value = 2166136261
    for offset in (0, span // 2, span):
        raw.seek(offset)
        window = raw.read(length)
        if len(window) != length:
            raise ArchiveError("计算 COMMIT 内容校验时原件截断")
        for byte in window:
            value = ((value ^ byte) * 16777619) & 0xffffffff
    return value


def export(link: Link, directory: Path, wanted: int | None = None) -> Path:
    """只读导出一轮；中断时保留断点，最终以独立回读校验的 .bin 和回执交付。"""
    info = link.status()
    if info.state != READY or not info.id or wanted not in (None, info.id):
        raise ArchiveError(f"没有指定的 READY 轮，车端状态 {info}")
    directory = directory.resolve()
    missing = [d for d in (directory, *directory.parents) if not d.exists()]
    directory.mkdir(parents=True, exist_ok=True)
    for d in reversed(missing):
        _sync_directory(d.parent)
    prefix = "tf-run" if info.medium == 2 else "run"
    dest = directory / f"{prefix}-{info.id:08x}.bin"
    with _run_lock(dest.with_suffix(".wired.lock")):
        if not dest.exists():
            part = dest.with_suffix(f".{info.size}.{info.crc:08x}.wired.part")
            with part.open("a+b") as raw:
                # 任意字节偏移可读；部分写入也必须通过最终全流 CRC 才能发布。
                offset = raw.tell()
                if offset > info.size:
                    raw.truncate(0)
                    offset = 0
                try:
                    while offset < info.size:
                        size = min(CHUNK, info.size - offset)
                        raw.write(link.read(info.id, offset, size, info.medium))
                        offset += size
                finally:
                    raw.flush()
                    os.fsync(raw.fileno())
                if not _verify(raw, info.size, info.crc):
                    raw.truncate(0)
                    os.fsync(raw.fileno())
                    raise ArchiveError("断点大小或 CRC32 不符，重试会从头导出")
            _publish(part, dest)
        expected = receipt_bytes(dest, info)
        receipt = dest.with_suffix(".wired.json")
        if not receipt.exists():
            # 先持久化临时回执，再无覆盖地发布；中断重连可由同一正式原件重建。
            out = tempfile.NamedTemporaryFile(dir=directory, delete=False)
            temp = Path(out.name)
            try:
                with out:
                    out.write(expected)
                    out.flush()
                    os.fsync(out.fileno())
                _publish(temp, receipt)
            finally:
                temp.unlink(missing_ok=True)
        verify_receipt(receipt, expected)
    return dest


def commit(link: Link, directory: Path, run_id: int, allow_partial: bool = False,
           source: str | None = None) -> None:
    """只对显式轮号提交；每次都复验持久原件和回执，复位后亦以相同三元组重试。"""
    directory = directory.resolve()
    nor = directory / f"run-{run_id:08x}.bin"
    tf = directory / f"tf-run-{run_id:08x}.bin"
    if source is None and tf.exists() and nor.exists():
        raise ArchiveError("两种介质有同轮号原件，请指定 --medium nor 或 tf")
    dest = tf if source == "tf" or (source is None and tf.exists()) else nor
    with _run_lock(dest.with_suffix(".wired.lock")):
        receipt = dest.with_suffix(".wired.json")
        metadata = json.loads(receipt.read_bytes())
        info = Status(metadata["state"], metadata["id"], metadata["size"], metadata["crc"],
                      metadata["partial"], metadata.get("flags"), metadata.get("medium"))
        if (info.id != run_id or info.state != READY or type(info.partial) is not bool or
                any(type(n) is not int or not 0 <= n <= 0xffffffff
                    for n in (info.state, info.id, info.crc)) or not info.id or
                type(info.size) is not int or not 0 <= info.size < 1 << 64 or
                (info.medium is not None and (type(info.medium) is not int or info.medium not in (1, 2))) or
                (info.flags is not None and (type(info.flags) is not int or not 0 <= info.flags <= 255))):
            raise ArchiveError("回执缺少有效的 READY 轮号或三元组")
        if (info.medium == 2) != (dest == tf):
            raise ArchiveError("回执介质与所选原件不符")
        if info.partial and not allow_partial:
            raise ArchiveError("此轮为部分记录，需显式指定 --allow-partial")
        verify_receipt(receipt, receipt_bytes(dest, info))
        current = link.status()
        # 老版本只有 partial；升级固件后仍能凭旧回执复验同轮，不推断当时缺失的原因位。
        medium = info.medium if info.medium is not None else (1 if current.medium is not None else None)
        reported = replace(current, flags=current.flags if info.flags is not None else None,
                           medium=current.medium if info.medium is not None else None)
        # 同介质已有其他 READY 轮时不重发。另一介质可同时 READY，须凭原介质回执幂等确认。
        if ((medium is None or current.medium == medium) and reported != info
                and (current.state, current.id) != (EMPTY, run_id)):
            raise ArchiveError(f"当前槽与待确认轮不符 {current}")
        if current.medium is None:
            raise ArchiveError("固件未声明介质身份，无法安全提交删除")
        identity = (run_id, info.size, info.crc, medium)
        with dest.open("rb") as saved:
            proof = content_check(saved, info.size)
        reply = link.request("COMMIT", *identity, proof)
        if len(reply) != len(identity) or tuple(extent(s) if i == 1 else word(s)
                                                 for i, s in enumerate(reply)) != identity:
            raise ArchiveError("COMMIT 回复三元组不符，可用原回执重试")


def run_number(value: str) -> int:
    """命令行轮号使用十进制或 0x 十六进制，限定为非零 uint32。"""
    number = int(value, 0)
    if not 0 < number <= 0xffffffff:
        raise argparse.ArgumentTypeError("轮号范围 1..0xffffffff")
    return number


def main() -> int:
    """有线维护入口；成功返回 0，通信或完整性失败返回 1。"""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default="COM3")
    sub = parser.add_subparsers(dest="op", required=True)
    sub.add_parser("status")
    export_cmd = sub.add_parser("export")
    commit_cmd = sub.add_parser("commit")
    for command in (export_cmd, commit_cmd):
        command.add_argument("directory", type=Path)
        command.add_argument("--run-id", type=run_number, required=command is commit_cmd)
    commit_cmd.add_argument("--allow-partial", action="store_true")
    commit_cmd.add_argument("--medium", choices=("nor", "tf"), help="两种介质轮号相同时选择原件")
    args = parser.parse_args()
    try:
        with open_port(args.port, DEFAULT_BAUD) as port:
            port.write_timeout = IO_WAIT_S
            link = Link(port)
            if args.op == "status":
                info = link.status()
                tf = TF_STATES[link.tf_state] if link.tf_state in range(len(TF_STATES)) else "unknown"
                print(("EMPTY", "WRITING", "READY", "FAULT")[info.state], f"id=0x{info.id:08x}",
                      f"bytes={info.size} crc32={info.crc:08x} partial={info.partial}",
                      f"flags={info.flags:#04x}" if info.flags is not None else "flags=unknown",
                      f"medium={MEDIA_NAMES.get(info.medium, 'legacy')} tf={tf}")
            elif args.op == "export":
                print(export(link, args.directory, args.run_id))
            else:
                commit(link, args.directory, args.run_id, args.allow_partial, args.medium)
                print(f"已确认归档 0x{args.run_id:08x}")
    except (OSError, ValueError, KeyError, TypeError) as exc:
        print(str(exc), file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
