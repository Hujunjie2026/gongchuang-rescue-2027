"""离线逐事件读取 COM3 导出的 SLG1 原件；依据 app/sample_log.h。标准输出为 JSON Lines。"""
import argparse
from collections.abc import Iterator
import json
from pathlib import Path
import struct
from typing import BinaryIO

from nrf_run import SAMPLE

BLOCK = 248
HEADER = struct.Struct("<BBI")
NAMES = ("", "hwt101", "bmi323", "tof_8x8", "dts_right", "dts_left", "dts_rear",
         "encoder", "battery", "route", "battery_adc")
SIZES = (0, 11, 12, 128, 23, 23, 2, 8, 8, SAMPLE.size, 2)
ROUTE_FIELDS = ("elapsed_ms step flags version encA encB hwt_ms yaw_cdeg target_cdeg wz_mdps "
                "imu_us acc_x_mg acc_y_mg acc_z_mg gyro_x_mdps gyro_y_mdps gyro_z_mdps "
                "nominal_l nominal_r actual_l actual_r").split()


def iter_events(raw: BinaryIO) -> Iterator[tuple[int, int, bytes]]:
    """从当前位置顺序读取定长块。返回类型、主控 uint32 微秒时标和完整载荷；损坏处报块偏移。"""
    offset = 0
    while block := raw.read(BLOCK):
        end = 6 + int.from_bytes(block[4:6], "little")
        if (len(block) != BLOCK or block[:4] != b"SLG1" or end > BLOCK
                or any(block[end:])):
            raise ValueError(f"SLG1 块格式错误，文件偏移 {offset}")
        pos = 6
        while pos < end:
            if end - pos < HEADER.size:
                raise ValueError(f"SLG1 事件头截断，文件偏移 {offset + pos}")
            kind, size, stamp = HEADER.unpack_from(block, pos)
            pos += HEADER.size
            if pos + size > end or (0 < kind < len(SIZES) and size != SIZES[kind]):
                raise ValueError(f"SLG1 事件长度错误，文件偏移 {offset + pos}")
            yield kind, stamp, block[pos:pos + size]
            pos += size
        offset += BLOCK


def decode(kind: int, stamp: int, payload: bytes) -> dict:
    """保留所有载荷字节，并按驱动原始量程解码。时标是主控接收时刻，单位 µs。"""
    row = {"sensor": NAMES[kind] if 0 < kind < len(NAMES) else "unknown",
           "type": kind, "mcu_us": stamp, "raw_hex": payload.hex()}
    if kind == 1:
        words = struct.unpack_from("<4h", payload, 2)
        row["frame_type"] = payload[1]
        if payload[1] == 0x52:
            row["wz_dps"] = words[2] * 2000 / 32768
        elif payload[1] == 0x53:
            row["yaw_deg"] = words[2] * 180 / 32768
    elif kind == 2:
        words = struct.unpack("<6h", payload)
        row["acc_mg"] = [v * 8000 / 32768 for v in words[:3]]
        row["gyro_dps"] = [v * 1000 / 32768 for v in words[3:]]
    elif kind == 3:
        row["zones_mm"] = struct.unpack("<64H", payload)
    elif kind in (4, 5, 6):
        row["range_word_mm"] = struct.unpack_from("<H", payload, 0 if kind == 6 else 13)[0]
    elif kind == 7:
        row["enc_a"], row["enc_b"] = struct.unpack("<ii", payload)
    elif kind == 8:
        row["adc_raw"], row["battery_mv"] = struct.unpack("<II", payload)
    elif kind == 9:
        row.update(zip(ROUTE_FIELDS, SAMPLE.unpack(payload), strict=True))
    elif kind == 10:
        row["adc_raw"] = struct.unpack("<H", payload)[0]
    return row


def main() -> None:
    """只读打开一份 SLG1 二进制归档，每个事件输出一行，遇到坏块终止。"""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("archive", type=Path)
    args = parser.parse_args()
    try:
        with args.archive.open("rb") as raw:
            for event in iter_events(raw):
                print(json.dumps(decode(*event), separators=(",", ":")))
    except (OSError, ValueError) as error:
        parser.exit(1, f"{error}\n")


if __name__ == "__main__":
    main()
