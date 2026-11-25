"""单轮预装与无线取回。0x28/0x1C 单轮协议，路径单位为 ‰/ms，原始样本固定 64 字节。"""
from __future__ import annotations

import json
import os
import struct
import time
import zlib
from pathlib import Path
from typing import TYPE_CHECKING

from nrf_run import SAMPLE, Rejected, RunError, _publish, _run_lock, _sync_directory, _verify, decode_csv
from .nrf_jog import MAX_DUTY, MAX_MS
from .nrf_plan import _unique_fields

if TYPE_CHECKING:
    from nrf_term import Link

STATUS, STEP, START, READ, COMMIT, STOP, FIELD_PLAN = OPS = range(1, 8)
EMPTY, STAGED, PREPARING, RUNNING, READY, FAULT = range(6)
STEP_DATA = struct.Struct("<hhHh")
STATUS_DATA = struct.Struct("<BBIIB")
CHUNK = 11  # 应答正文 15 字节扣除 4 字节回显偏移。
BATCH = 64 * CHUNK  # 每批最多 64 笔 READ，然后写盘并 fsync。
ERASE_WAIT_S = 75.0  # 全槽擦除最长约 60 秒，另留无线应答时间。


def load_route(path: Path) -> list[bytes]:
    """打开串口前校验全部步骤，返回顺序与 CRC 输入一致的八字节记录。"""
    raw = json.loads(path.read_text(encoding="utf-8-sig"), object_pairs_hook=_unique_fields)
    if not isinstance(raw, list) or not 1 <= len(raw) <= 64:
        raise ValueError("预装路径须为 1..64 步的 JSON 数组")
    route = []
    total = 0
    for index, entry in enumerate(raw):
        wheels = entry.get("wheels") if isinstance(entry, dict) and entry.keys() <= {"wheels", "turn_cdeg"} else None
        if not isinstance(wheels, list) or len(wheels) != 3 or any(type(v) is not int for v in wheels):
            raise ValueError(f"步骤 {index} 须为 wheels 三个整数")
        left, right, ms = wheels
        if max(abs(left), abs(right)) > MAX_DUTY or not 1 <= ms <= MAX_MS:
            raise ValueError(f"步骤 {index} 超出 ±{MAX_DUTY}‰ 或 1..{MAX_MS} ms")
        total += ms
        turn = entry.get("turn_cdeg", 0)
        if type(turn) is not int or not -18000 <= turn <= 18000:
            raise ValueError(f"步骤 {index} 的 turn_cdeg 须为 -18000..18000 的整数")
        if turn and (left == 0 or left != right):
            raise ValueError(f"步骤 {index} 的非零转角要求左右同值且非零")
        route.append(STEP_DATA.pack(left, right, ms, turn))
    if total > 120000:
        raise ValueError("整条路径累计超过 120000 ms")
    return route


def _ready_log(run_id: int, partial: int, size: int) -> str:
    """根据 READY 元数据提示取回本轮原始记录，size 为字节数。"""
    kind = "部分记录" if partial else "完整记录"
    return f"READY：{kind}已封存（{size} 字节），请用 --download-run DIR --run-id {run_id:#010x} 取回"


def _stage_run_id(link: Link, resume_id: int | None, max_steps: int) -> int:
    """根据 EMPTY 高水位分配轮号；显式恢复仅接受同一 STAGED 轮及兼容的已存步数。"""
    actual, body = link.run_request(STATUS, 0)
    life, partial, size, _, staged = STATUS_DATA.unpack_from(body)
    if life == READY:
        raise RunError(_ready_log(actual, partial, size))
    if resume_id is None:
        if life != EMPTY:
            raise RunError(f"已有轮 {actual:#010x}，生命周期 {life}")
        run_id = max(actual + 1, int(time.time()))
        if run_id > 0xFFFFFFFF:
            raise RunError("新轮号超出 uint32，无法启动")
    else:
        if actual != resume_id or life != STAGED or staged > max_steps:
            raise RunError(f"无法恢复暂存路径，当前轮 {actual:#010x}，生命周期 {life}，已有 {staged} 步")
        run_id = resume_id
    print(f"run_id={run_id:#010x}", flush=True)
    return run_id


def preload_start(link: Link, route: list[bytes], resume_id: int | None) -> int:
    """按索引预装整份 PC 路线，全部确认后才发送 START。"""
    run_id = _stage_run_id(link, resume_id, len(route))
    # 重连时也从索引零核对相同内容，由车端拒绝冲突的已有步骤。
    for index, data in enumerate(route):
        link.run_request(STEP, run_id, index, data)
    return _start_staged(link, run_id, len(route), zlib.crc32(b"".join(route)))


def start_field5(link: Link, resume_id: int | None) -> int:
    """选择固件内置的 5 m 场地路线 v1，按车端确认的步数及步骤 CRC32 请求启动。"""
    run_id = _stage_run_id(link, resume_id, 64)
    # FIELD_PLAN 的 12 字节正文由 Link 补零；收到匹配 OK 后才读取固件的路线摘要。
    _, body = link.run_request(FIELD_PLAN, run_id, 1)
    count, checksum = struct.unpack_from("<BI", body)
    if not 1 <= count <= 64:
        raise RunError(f"轮 {run_id:#010x} FIELD_PLAN 返回无效步数 {count}")
    return _start_staged(link, run_id, count, checksum)


def _start_staged(link: Link, run_id: int, count: int, checksum: int) -> int:
    """显式启动已确认的路线；应答超时仅查询本轮状态，部分记录提示取回。"""
    try:
        link.run_request(START, run_id, count, struct.pack("<I", checksum))
    except TimeoutError:
        # START 已可能执行；只查询该轮生命周期，避免重复启动。
        _, snapshot = link.run_request(STATUS, run_id)
        life, partial, size, _, _ = STATUS_DATA.unpack_from(snapshot)
        if life == PREPARING:
            outcome = "PREPARING：车端预检中"
        elif life == RUNNING:
            outcome = "RUNNING：路线正在执行"
        elif life == READY:
            outcome = _ready_log(run_id, partial, size)
            if partial:
                raise RunError(outcome) from None
        else:
            state = {EMPTY: "EMPTY", STAGED: "STAGED", FAULT: "FAULT"}.get(life, str(life))
            raise RunError(f"轮 {run_id:#010x} 启动未确认，车端状态 {state}") from None
    else:
        outcome = "START 已受理，实际执行须以车端预检和运行状态为准"
    print(f"run_id={run_id:#010x} {outcome}")
    return run_id


def _save(link: Link, run_id: int, dest: Path, size: int, crc: int) -> None:
    """从已落盘的完整 READ 前缀续读，正常按批同步，中断时同步批内前缀。"""
    part = dest.with_suffix(f".{size}.{crc:08x}.part")
    if not dest.exists():
        with part.open("a+b") as f:
            end = f.tell()
            # 完整短尾直接复验；未完成时只丢弃可能撕裂的最后一个 READ，旧整批断点也对齐。
            offset = end if end == size else (end // CHUNK * CHUNK if end < size else 0)
            f.truncate(offset)
            _sync_directory(part.parent)
            try:
                while offset < size:
                    try:
                        _, body = link.run_request(READ, run_id, offset)
                    except TimeoutError:
                        # 同一事务的无线重发已耗尽，只额外请求同一偏移一次。
                        _, body = link.run_request(READ, run_id, offset)
                    if len(body) != 4 + CHUNK or int.from_bytes(body[:4], "little") != offset:
                        raise RunError(f"READ 长度或偏移回显错误，期望偏移 {offset}")
                    # 完整应答进入文件缓冲区后才推进；尾块只写实际长度。
                    count = min(CHUNK, size - offset)
                    f.write(body[4:4 + count])
                    offset += count
                    if offset % BATCH == 0 and offset < size:
                        f.flush()
                        os.fsync(f.fileno())
            finally:
                # 超时、断连或正常收尾都同步已验证的连续前缀；下次从文件长度恢复。
                f.flush()
                os.fsync(f.fileno())
            if not _verify(f, size, crc):
                f.truncate(0)
                os.fsync(f.fileno())
                raise RunError("临时文件大小或 CRC32 不符，已清空断点，可重新下载")
        _publish(part, dest)

    # 已发布而 COMMIT 确认丢失时走同一路重新校验；文件冲突一律保留。
    with dest.open("r+b") as saved:
        os.fsync(saved.fileno())
        if not _verify(saved, size, crc):
            raise RunError(f"本地同名文件与该轮不符，保留双方：{dest}")
    _sync_directory(dest.parent)


def _store_status(link: Link, deadline: float) -> tuple[int, bytes]:
    """擦除期间 STATUS 可超时或返回 BUSY；在 PC 单调秒截止前等待可读状态。"""
    while True:
        try:
            return link.run_request(STATUS, 0)
        except Rejected as exc:
            if exc.status != 1:
                raise
        except TimeoutError:
            pass
        if time.monotonic() >= deadline:
            raise TimeoutError("车端存储状态仍未确认，可重连继续")
        time.sleep(0.5)


def _commit(link: Link, run_id: int, size: int, crc: int) -> None:
    """删除回包丢失时检查高水位；只有同轮仍 READY 才重发相同确认。"""
    deadline = time.monotonic() + ERASE_WAIT_S
    while True:
        try:
            link.run_request(COMMIT, run_id, size, struct.pack("<I", crc))
            return
        except Rejected as exc:
            if exc.status not in (1, 3):
                raise
        except TimeoutError:
            pass
        current, body = _store_status(link, deadline)
        if body[0] == EMPTY and current >= run_id:
            return
        life, _, reported_size, reported_crc, _ = STATUS_DATA.unpack_from(body)
        if (current, life, reported_size, reported_crc) != (run_id, READY, size, crc):
            raise RunError(f"未确认已删除轮 {run_id:#010x}；当前轮 {current:#010x}，生命周期 {life}")
        if time.monotonic() >= deadline:
            raise TimeoutError("COMMIT 仍未确认，本地原件已保存，可重连继续")
        time.sleep(0.5)


def download(link: Link, directory: Path, wanted: int | None) -> Path:
    """锁定 READY 的一轮，逐批恢复；持久发布并复验原始字节后才提交删除确认。"""
    run_id, body = _store_status(link, time.monotonic() + ERASE_WAIT_S)
    life, partial, size, crc, _ = STATUS_DATA.unpack_from(body)
    directory = directory.resolve()
    if life == EMPTY and wanted is not None and run_id >= wanted:
        # 可能上次 COMMIT 后整个链路掉线。只用本地回执和原件复验指定轮，绝不再发删除。
        saved = directory / f"run-{wanted:08x}.bin"
        with saved.with_suffix(".receipt").open("rb") as receipt:
            metadata = receipt.read()
        if len(metadata) == STATUS_DATA.size:
            _, _, expected_size, expected_crc, _ = STATUS_DATA.unpack(metadata)
            with saved.open("rb") as f:
                if _verify(f, expected_size, expected_crc):
                    print(f"高水位 {run_id:#010x}，已确认本地记录 {saved}")
                    return saved
        raise RunError("车端已删除，本地回执或文件校验失败")
    if life != READY or not run_id or (wanted is not None and wanted != run_id):
        raise RunError(f"当前轮 {run_id:#010x} 生命周期 {life}，需要 READY")
    if size % SAMPLE.size:
        raise RunError(f"记录长度 {size} 不是 {SAMPLE.size} 字节样本的整数倍")
    missing = [p for p in (directory, *directory.parents) if not p.exists()]
    directory.mkdir(parents=True, exist_ok=True)
    for path in reversed(missing):
        _sync_directory(path.parent)
    dest = directory / f"run-{run_id:08x}.bin"
    print(f"run_id={run_id:#010x} partial={partial} size={size} crc32={crc:08x}", flush=True)
    with _run_lock(dest.with_suffix(".receipt")) as receipt:
        _save(link, run_id, dest, size, crc)
        # 重连时即使车端已删除，仍可用同轮 STATUS 元数据重新验证原始文件。
        receipt.seek(0)
        receipt.truncate()
        receipt.write(body[:STATUS_DATA.size])
        receipt.flush()
        os.fsync(receipt.fileno())
        _sync_directory(directory)
        print(f"原始记录已保存 {dest}", flush=True)
        _commit(link, run_id, size, crc)
    return dest
