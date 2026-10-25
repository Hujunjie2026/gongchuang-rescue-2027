# Tools — PC 端工具

计划包含：nRF 遥测和调参上位机、SD 卡日志解析、协议定义生成器（`protocol/`，从 YAML 生成 C 和 Python 代码）、标定工具。

## ⚠️ 打开 COM 口时防止主控复位

核心板 CH340 的 DTR/RTS 接了一键下载电路（会触发 RST 和 BOOT0）。用 pyserial 打开串口前，先把 DTR 和 RTS 设为无效：

```python
import serial

ser = serial.Serial()
ser.port = "COM5"
ser.baudrate = 115200
ser.dtr = False      # 必须在 open() 之前设置
ser.rts = False
ser.open()
```

用串口助手时，也要先关闭 DTR 和 RTS 的自动控制。

## 工具一览

| 脚本 | 用途 |
|---|---|
| `serial_term.py` | 串口终端：看启动日志、敲命令行命令（`--send`、`--seconds` 便于脚本调用） |
| `uart_loop.py` | 经 MIXHUB 串口 A 与主控 USART2 双向互发 CRC 数据包，统计两个方向的丢字节和错误（T12-A） |
| `loop_pkt.py` | 回环测试包的 CRC、编码、解析（与固件 `protocol/loop_pkt.c` 同格式，共用金标准向量） |
| `maix_sim.py` | 用 `Code/Vision/link` 扮演 MaixCAM2，与主控 vision_link 任务按协议双向收发，统计丢帧、往返延迟、时钟漂移（T12-B） |
| `flash.py` | 一条命令：编译 → 进 Bootloader（`reboot boot`，失败时 DTR/RTS）→ 烧录 → Go → 读启动日志，见 `Code/Firmware/README.md` §7.1 |

电脑端测试：`.venv\Scripts\python -m pytest tests`。

## Python 环境

```powershell
cd Code/Tools
python -m venv .venv
.venv\Scripts\activate
pip install pyserial numpy matplotlib pyyaml pytest
```

`.venv/` 已被 `.gitignore` 排除，不会提交到仓库。
