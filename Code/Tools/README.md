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
| `nrf_term.py` | nRF 遥测终端。普通监视和 `--all` 从打开串口起只接收。开发时显式使用 `--diag`、`--ping`、`--param-get` 等进行台架测试（T7、nrf-link.md §5）。 |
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
.\Code\Tools\.venv\Scripts\python.exe Code/Tools/nrf_term.py --port COM6 --all
```

赛前运行一次即可。无需选择模式或追加 `--passive`：等待 KEY0、启动、暂时收不到状态以及恢复期间均不发上行。未指定时长就持续到赛后 Ctrl+C；`--seconds` 从开始监听计时，不是从按键计时。视图只显示主控自主广播的通道，过期样本不当实时值。需要启动前主动采集时，另行显式使用 `--diag mid` 或台架计划，不用于比赛。转速按相邻编码器样本与标称 64000 计数/输出轴圈估算。

调试模式下使用 `--wheels LEFT RIGHT MS`。左右履带的占空比分别为 −300 至 +300‰，正值向前、负值向后，时限为 1–65535 ms。例：`--wheels 100 100 3000` 使双履带前进 3 秒，`--wheels 0 -80 500` 使右履带单独后退半秒。`--jog DUTY MS` 等效于两侧使用相同占空比。`--wheels 0 0 0` 立即请求停车。

电脑先查实主控支持双履带协议，再单次发送启动命令，每 150 ms 用原动作序号保活。主控按指令时限或 500 ms 失联时限先到者停车。保活和诊断续租每次等待确认 55 ms，允许使用同一序号补发两次，整个确认窗口至多 220 ms。已确认的保活覆盖剩余动作时长后，终端结束保活。启动或保活最终未确认时，终端列出超时或拒绝原因并监听停车。诊断租约从发送前保守计时；现有 3 秒租约已覆盖动作和 1 秒收尾时不额外续租，长动作仍提前续租。未装点阵时加 `--streams enc` 单独验收双轮。

验收输出包含右 A、左 B 的计数序列、按电脑收到时刻分组的完整点阵，以及停稳判定。请求驱动的履带须沿预期方向移动至少 64 计数（标称输出轴一圈的 0.1%），未驱动侧的整个采样过程须保持在此阈值以内。停车后的三个连续双轮样本须相同。选择点阵时，检查指令窗口内及结束后均有完整帧。履带对地位移还需现场观察。

多步骤测试在电脑上编排。例如把以下内容保存为 UTF-8 的 `bench.json`，从项目根目录运行 `.\Code\Tools\.venv\Scripts\python.exe Code/Tools/nrf_term.py --port COM6 --plan bench.json`。程序打开串口前校验整份文件。每个动作均采集并验收双轮和点阵，某一步失败会终止后面的动作。

```json
[
  {"monitor_s": 2},
  {"wheels": [100, 100, 3000]},
  {"monitor_s": 2}
]
```

数组中的两轮值按左、右排列。可用 `[-80,-80,1000]` 测后退，用 `[-80,80,1000]` 测转向，用 `[80,0,1000]` 测单侧；时间均为毫秒。调整步骤顺序、占空比或时长只需编辑电脑上的 JSON。

### 跑偏观测：同时记录六轴、航向与双轮

在仓库根目录执行以下命令，静置采集 5 秒。输出带单位、主控样本时标和电脑接收相对时间，可在 PowerShell 命令末尾加 `> stationary.txt` 保存。四个可选通道为 `imu`（BMI323）、`hwt101`（航向和 Z 角速度）、`enc`（双轮原始计数）、`tof`（完整点阵）。

```powershell
.\Code\Tools\.venv\Scripts\python.exe Code/Tools/nrf_term.py --port COM6 --capture 5 --streams enc,imu,hwt101
```

以下为**会驱动履带**的调试计划。确认场地和供电后才运行。每个运动步骤必须选择 `enc`；其余通道按测试需要选择。未写 `streams` 的旧运动计划继续采集编码器和点阵。

```json
[
  {"capture_s": 5, "streams": ["imu", "hwt101", "enc"]},
  {"wheels": [100, 100, 3000], "streams": ["enc", "imu", "hwt101", "tof"]},
  {"capture_s": 3, "streams": ["imu", "hwt101", "enc"]}
]
```

比较跑偏时要对齐时间窗口。运动摘要的 `delta(A,B)` 和 `yaw_delta_deg` 都从起步前基线算到停车收尾。如果只比较驱动期间，用 `drive_yaw_delta_deg`，并从编码器逐样本输出中取同一 `rx_ms` 窗口内的增量。右轮 A 向前计数增加，左轮 B 向前计数减少，因此直行时比较两侧增量的绝对值。BMI323 的角速度按传感器自身轴向给出，使用前先用已知方向的小角度转动核对其 Z 轴与 HWT101 的符号。横向偏移距离需用地面标记或独立位置测量。
