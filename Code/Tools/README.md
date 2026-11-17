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
| `soak.py` | 全系统浸泡测试：maix_sim 满频率收发 + nRF 只收遥测 + 命令行每秒只读查询 + 每分钟 `top`，结束时汇总 CPU、栈余量、复位、各类错误计数与链路速率（T15）；`--cli COM3 --data COM5 --radio COM6 --minutes 30` |
| `nrf_term.py` | nRF 遥测终端：经 USB_24RF 显示车上遥测；`--ping` 测往返时间和丢包，`--burst` 测吞吐量，`--param-get/--param-set/--drive` 发带序号的命令（30 ms 等应答、随机退避后重发，最多 5 次），`--cmd-test` 测命令首发 / 最终成功率并核对只执行一次（T7、nrf-link.md §5）。**正式比赛用 --all --passive，从赛前起仅接收** |
| `nrf_msg.py` | nRF 链路消息的打包解包（与固件 `protocol/nrf_msg.c` 同规格，共用金标准向量）；帧层用 `Code/Vision/link/maix_link.py` |
| `nrf_diag.py` | 经 `nrf_term.py --port COM6 --diag mid` 读取六轴 IMU、8×8 点阵、双编码器和健康状态；`snapshot` 抓单张，`bench` 比较三档。命令与字段见[无线协议 §3.1](../../Docs/protocols/nrf-link.md)，满载实测见 [T7](../../Docs/tests/measurement-guide.md)。 |
| `nrf_probe.py` | nRF 空中参数摸底实验：GT-24 逐个组合收发，找出 USB_24RF 没有公开的参数；`scan` 做 RPD 信道扫描（T7） |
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

装车后只用无线观察 HWT101：在仓库根目录运行
`.\Code\Tools\.venv\Scripts\python.exe Code/Tools/nrf_term.py --port COM6 --seconds 60`。
默认模式不发送命令；每秒显示当前航向角和 Z 轴角速度。使用电脑实际识别到的无线 COM 号，无需主控 USB。

查看整车器件，在仓库根目录运行：

```powershell
.\Code\Tools\.venv\Scripts\python.exe Code/Tools/nrf_term.py --port COM6 --all --seconds 180
```

调试模式自动订阅中档诊断；比赛模式被动接收车端自主发出的双轮编码器和完整 8×8 点阵。正式比赛在上面命令加 `--passive`，并在启动比赛前运行：从打开串口起零上行，进入比赛自动显示，无需触碰电脑。转速按相邻编码器采样和项目标称的 64000 计数/输出轴圈换算；计数不变不能证明编码器插头接好。没有电流反馈、舵机实测角度或摄像头视频的通道。缺测的模块不影响已接器件显示。
