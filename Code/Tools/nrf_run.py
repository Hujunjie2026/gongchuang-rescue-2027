"""路线应答错误、本地归档文件工具和历史 64 字节样本的离线解码。"""
from __future__ import annotations

import csv
import os
import struct
import tempfile
import zlib
from collections.abc import Iterator
from contextlib import contextmanager
from pathlib import Path
from typing import BinaryIO

STATUS_NAMES = {1: "BUSY", 2: "INVALID", 3: "WRONG_RUN", 4: "IO"}
SAMPLE = struct.Struct("<IBBHiiIhhiI3i3i4h")


class RunError(RuntimeError):
    """单轮状态、文件完整性或协议校验不允许继续。"""


class Rejected(RunError):
    """车端明确拒绝请求，保留协议状态以区分忙碌和参数错误。"""

    def __init__(self, op: int, run_id: int, status: int) -> None:
        """记录操作码、uint32 轮号和响应状态。"""
        super().__init__(f"op={op} run={run_id:#010x}: {STATUS_NAMES.get(status, status)}")
        self.status = status


def _sync_directory(path: Path) -> None:
    """POSIX 刷新目录项；Windows 发布时使用写穿透移动。"""
    if os.name != "nt":
        fd = os.open(path, os.O_RDONLY)
        try:
            os.fsync(fd)
        finally:
            os.close(fd)


def _publish(source: Path, dest: Path) -> None:
    """在同目录持久、原子地发布已经 fsync 的文件；同名目标存在时失败。"""
    if os.name == "nt":
        import ctypes
        move = ctypes.WinDLL("kernel32", use_last_error=True).MoveFileExW
        move.argtypes = (ctypes.c_wchar_p, ctypes.c_wchar_p, ctypes.c_uint32)
        move.restype = ctypes.c_int
        # MOVEFILE_WRITE_THROUGH=8，未设置 REPLACE_EXISTING，避免覆盖其他轮次。
        if not move(str(source), str(dest), 8):
            raise ctypes.WinError(ctypes.get_last_error())
    else:
        os.link(source, dest)
        _sync_directory(dest.parent)
        source.unlink()


@contextmanager
def _run_lock(path: Path) -> Iterator[BinaryIO]:
    """锁定该轮本地回执，进程退出时系统释放锁；回执保留已校验的 STATUS 元数据。"""
    with path.open("a+b") as lock:
        lock.seek(0)
        if os.name == "nt":
            import msvcrt
            msvcrt.locking(lock.fileno(), msvcrt.LK_NBLCK, 1)
        else:
            import fcntl
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        yield lock


def _verify(handle: BinaryIO, size: int, checksum: int) -> bool:
    """从磁盘文件起点流式复算字节数和 CRC32，不依赖接收时的内存。"""
    handle.seek(0)
    crc = 0
    while block := handle.read(65536):
        crc = zlib.crc32(block, crc)
    return handle.tell() == size and crc == checksum


def decode_csv(source: Path) -> Path:
    """离线将 64 字节 v1 小端样本转为同名 CSV，保留原始字段和四个标志位。"""
    dest = source.with_suffix(".csv")
    columns = ("elapsed_ms step flags version encA encB hwt_ms yaw_cdeg target_cdeg wz_mdps imu_us "
               "acc_x acc_y acc_z gyro_x gyro_y gyro_z nominal_l nominal_r actual_l actual_r "
               "hwt_fresh bmi_valid straight final").split()
    out = tempfile.NamedTemporaryFile(mode="w", encoding="utf-8", newline="", dir=dest.parent, delete=False)
    temp = Path(out.name)
    try:
        with out, source.open("rb") as raw:
            writer = csv.writer(out)
            writer.writerow(columns)
            while block := raw.read(SAMPLE.size):
                if len(block) != SAMPLE.size:
                    raise RunError(f"样本截断，文件偏移 {raw.tell() - len(block)}")
                fields = SAMPLE.unpack(block)
                if fields[3] != 1:
                    raise RunError(f"不支持的样本版本 {fields[3]}")
                writer.writerow((*fields, *((fields[2] >> bit) & 1 for bit in range(4))))
            out.flush()
            os.fsync(out.fileno())
        _publish(temp, dest)
    finally:
        temp.unlink(missing_ok=True)
    return dest
