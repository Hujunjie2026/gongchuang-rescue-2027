"""MaixCAM2 ⇄ STM32 链路的消息层：各消息 payload 的打包与解包（与固件 protocol/maix_msg.c 同一规格）。

依据：Docs/protocols/maixcam-stm32.md v0.2 §3（字段顺序、单位、长度）与 §2 约定 5–7。
两端共用金标准向量 Code/Firmware/protocol/vectors/maix_msgs.txt。只用标准库。

每条消息是一个 dataclass，字段顺序与协议表一致；``pack(msg)`` 得到 payload，
``unpack(msg_id, payload)`` 返回 (结果, 消息)。结果为 ``OK`` / ``UNKNOWN`` / ``LEN_MISMATCH``。
"""

from __future__ import annotations

import struct
from dataclasses import astuple, dataclass, field
from typing import Union

# 消息类型（协议 §3）
HEARTBEAT = 0x01
TIME_SYNC_REQ = 0x02
POSE = 0x03
CONFIG = 0x04  # v0.2：payload 未定义，本阶段不实现
STATUS = 0x81
TIME_SYNC_RESP = 0x82
TARGETS = 0x83
OPPONENT = 0x84
LANDMARKS = 0x85
CLAW_CHECK = 0x86

# 解包结果
OK = 0
UNKNOWN = 1
LEN_MISMATCH = 2

# TARGETS、LANDMARKS 每帧最多条目数：(247 − 5) / 8
MAX_ITEMS = 30


@dataclass
class Heartbeat:
    """HEARTBEAT（7 字节）：mcu_us µs，mode 0 调试/1 比赛/2 结束，side 0 红/1 蓝，start_zone 1–4。"""

    mcu_us: int = 0
    mode: int = 0
    side: int = 0
    start_zone: int = 1


@dataclass
class TimeSyncReq:
    """TIME_SYNC_REQ（4 字节）：STM32 发请求的时刻 µs。"""

    mcu_us: int = 0


@dataclass
class Pose:
    """POSE（10 字节，场地坐标系）：x、y mm，theta 0.01°（−18000, 18000]。"""

    mcu_us: int = 0
    x: int = 0
    y: int = 0
    theta: int = 0


@dataclass
class Status:
    """STATUS（6 字节）：两路相机是否正常、帧率；err_flags 保留填 0（v0.2）。"""

    cam_main_ok: int = 0
    cam_front_ok: int = 0
    fps_main: int = 0
    fps_front: int = 0
    err_flags: int = 0


@dataclass
class TimeSyncResp:
    """TIME_SYNC_RESP（8 字节）：mcu_us 原样返回；cam_us 为收到请求时刻的相机时钟（v0.2）。"""

    mcu_us: int = 0
    cam_us: int = 0


@dataclass
class Target:
    """TARGETS 的一个目标（8 字节，车体坐标系）：cls 见协议 §3，x/y mm，conf 0–255，flags 保留填 0。"""

    cls: int = 0
    track_id: int = 0
    x: int = 0
    y: int = 0
    conf: int = 0
    flags: int = 0


@dataclass
class Targets:
    """TARGETS（5 + 8n 字节）：cam_us 曝光时刻，items 最多 30 个。"""

    cam_us: int = 0
    items: list[Target] = field(default_factory=list)


@dataclass
class Opponent:
    """OPPONENT（16 字节，车体坐标系）：x/y mm，vx/vy mm/s，heading 0.01°。"""

    cam_us: int = 0
    valid: int = 0
    x: int = 0
    y: int = 0
    vx: int = 0
    vy: int = 0
    heading: int = 0
    conf: int = 0


@dataclass
class Landmark:
    """LANDMARKS 的一个地标（8 字节，车体坐标系）：type 0 围栏底线/1 角点/2 紫色围栏/3 出发区/4 安全区中心。"""

    type: int = 0
    x: int = 0
    y: int = 0
    angle: int = 0
    conf: int = 0


@dataclass
class Landmarks:
    """LANDMARKS（5 + 8n 字节）：cam_us 曝光时刻，items 最多 30 个。"""

    cam_us: int = 0
    items: list[Landmark] = field(default_factory=list)


@dataclass
class ClawCheck:
    """CLAW_CHECK（12 字节）：爪内各类数量；ahead bit0 减速带、bit1 斜坡；ahead_dist mm（ahead 为 0 时填 0）。"""

    cam_us: int = 0
    n_supply: int = 0
    n_core: int = 0
    n_casualty: int = 0
    n_danger: int = 0
    n_unknown: int = 0
    ahead: int = 0
    ahead_dist: int = 0


Msg = Union[Heartbeat, TimeSyncReq, Pose, Status, TimeSyncResp, Targets, Opponent, Landmarks, ClawCheck]

# 定长消息：msg_id → (类, struct 格式)。格式按协议表逐字段，小端、无填充
_FIXED: dict[int, tuple[type, str]] = {
    HEARTBEAT: (Heartbeat, "<IBBB"),
    TIME_SYNC_REQ: (TimeSyncReq, "<I"),
    POSE: (Pose, "<Ihhh"),
    STATUS: (Status, "<BBBBH"),
    TIME_SYNC_RESP: (TimeSyncResp, "<II"),
    OPPONENT: (Opponent, "<IBhhhhhB"),
    CLAW_CHECK: (ClawCheck, "<IBBBBBBh"),
}
# 变长消息：msg_id → (列表类, 条目类, 条目格式)；固定头都是 cam_us(u32) + n(u8)
_LIST: dict[int, tuple[type, type, str]] = {
    TARGETS: (Targets, Target, "<BBhhBB"),
    LANDMARKS: (Landmarks, Landmark, "<BhhhB"),
}
_LIST_HEAD = "<IB"
_ID_OF = {cls: mid for mid, (cls, _) in _FIXED.items()} | {cls: mid for mid, (cls, _, _) in _LIST.items()}


def msg_id_of(msg: Msg) -> int:
    """取消息对应的 msg_id。

    Args:
        msg: 消息对象。

    Returns:
        msg_id。
    """
    return _ID_OF[type(msg)]


def pack(msg: Msg) -> bytes:
    """把消息打包成 payload。

    Args:
        msg: 消息对象（字段需在协议规定的取值范围内）。

    Returns:
        payload 字节。

    Raises:
        ValueError: 列表消息超过 30 个条目。
        struct.error: 字段值超出其类型范围。
    """
    mid = msg_id_of(msg)
    if mid in _FIXED:
        return struct.pack(_FIXED[mid][1], *astuple(msg))
    _, _, item_fmt = _LIST[mid]
    if len(msg.items) > MAX_ITEMS:
        raise ValueError("TARGETS/LANDMARKS 最多 30 个条目（整帧 ≤ 256 字节）")
    head = struct.pack(_LIST_HEAD, msg.cam_us, len(msg.items))
    return head + b"".join(struct.pack(item_fmt, *astuple(it)) for it in msg.items)


def unpack(msg_id: int, payload: bytes) -> tuple[int, Msg | None]:
    """把收到的 payload 解包成消息。

    Args:
        msg_id: 帧里的 msg_id。
        payload: payload 字节。

    Returns:
        (结果, 消息)：结果为 OK 时消息有效；UNKNOWN（不认识或未实现，含 CONFIG）、
        LEN_MISMATCH（长度与消息定义不符）时消息为 None。
    """
    if msg_id in _FIXED:
        cls, fmt = _FIXED[msg_id]
        if len(payload) != struct.calcsize(fmt):
            return LEN_MISMATCH, None
        return OK, cls(*struct.unpack(fmt, payload))
    if msg_id in _LIST:
        list_cls, item_cls, item_fmt = _LIST[msg_id]
        head_len = struct.calcsize(_LIST_HEAD)
        item_len = struct.calcsize(item_fmt)
        if len(payload) < head_len:
            return LEN_MISMATCH, None
        cam_us, n = struct.unpack_from(_LIST_HEAD, payload, 0)
        # n 不超过 30，且 len 必须正好是 5 + 8n（v0.2 约定 6）
        if n > MAX_ITEMS or len(payload) != head_len + item_len * n:
            return LEN_MISMATCH, None
        items = [item_cls(*struct.unpack_from(item_fmt, payload, head_len + item_len * i)) for i in range(n)]
        return OK, list_cls(cam_us, items)
    return UNKNOWN, None
