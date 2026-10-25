# link — MaixCAM2 ⇄ STM32 协议的 Python 实现

> **@视觉队员：请审查本目录。** 这是按 [`Docs/protocols/maixcam-stm32.md`](../../../Docs/protocols/maixcam-stm32.md) **v0.2** 写的 Python 版协议库，固件端（C）在 `Code/Firmware/protocol/maix_link.*`、`maix_msg.*`、`time_sync.*`。v0.2 补齐了 v0.1 的 12 处歧义（帧上限 256 字节含头尾、CRC 小端、seq 一个计数器、单位与枚举、CONFIG 暂不实现、时间同步取「收到请求那一刻」等），请确认这些约定符合你的实现计划；要改协议走分支 + PR，两端同时改。

## 文件

| 文件 | 内容 |
|---|---|
| `maix_link.py` | 帧层：`encode_frame(msg_id, seq, payload)`；`FrameRx().feed(bytes, on_frame)` 逐字节解析（半帧、粘包、垃圾字节、CRC 错、版本不符、len 超限都能处理），`stats` 里有按 seq 统计的丢帧数 |
| `maix_msg.py` | 消息层：每条消息一个 dataclass，`pack(msg)` → payload，`unpack(msg_id, payload)` → `(OK/UNKNOWN/LEN_MISMATCH, msg)` |
| `time_sync.py` | 时钟偏移估计（STM32 端用，Python 版供电脑分析）；**MaixCAM2 端只需要**：收到 `TIME_SYNC_REQ` 时立刻记下本地 µs 时钟，原样带回 `mcu_us` 回一个 `TIME_SYNC_RESP` |
| `tests/test_link.py` | pytest，与固件 C 测试共用金标准向量 `Code/Firmware/protocol/vectors/maix_*.txt` |

只用标准库（`struct`、`binascii`、`dataclasses`），电脑和 MaixCAM2（MaixPy）上都能直接 import。

## 在 MaixCAM2 上的最小用法（示意）

```python
from maix import uart, time  # MaixPy
import maix_link, maix_msg as mm

ser = uart.UART("/dev/ttyS0", 921600)        # 设备名以 MaixCAM2 引脚图为准（待核实）
rx = maix_link.FrameRx()
seq = 0

def send(msg):
    global seq
    ser.write(maix_link.encode_frame(mm.msg_id_of(msg), seq, mm.pack(msg)))
    seq = (seq + 1) % 256

def on_frame(mid, s, payload):
    t_rx = time.ticks_us() & 0xFFFFFFFF          # 先取时钟：协议 v0.2 §4「收到请求那一刻」
    res, msg = mm.unpack(mid, payload)
    if res == mm.OK and mid == mm.TIME_SYNC_REQ:
        send(mm.TimeSyncResp(msg.mcu_us, t_rx))

while True:
    rx.feed(ser.read(), on_frame)
    # …检测完一帧后：send(mm.Targets(cam_us, [mm.Target(cls, tid, x, y, conf, 0), ...]))
```

## 已做的验证

- 电脑端：`Code/Tools/.venv/Scripts/python -m pytest Code/Vision/link/tests`（22 项，含金标准向量；解析器的 16 个场景读 `maix_parse.txt`，与固件 C 测试共用）。
- 端到端：`Code/Tools/maix_sim.py` 用本目录的代码扮演 MaixCAM2，经 MIXHUB 串口 A 与主控 vision_link 任务互发全部消息 60 s，两个方向零丢帧、零错误，往返延迟约 1.6 ms（[`Docs/tests/measurement-guide.md`](../../../Docs/tests/measurement-guide.md) T12-B）。还没有在真正的 MaixCAM2 上跑过。
