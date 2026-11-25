# Tools — PC 端工具

无线终端默认被动记录遥测。需要取回一轮的全部本地记录时使用有线归档工具。

### 停车后通过 COM3 归档

在本目录运行 `python wired_run.py --port COM3 watch ./runs`，保持窗口打开。工具等待连接，向主控提供电脑的 UTC 时钟，停车后自动补导已封存的各轮。拔线后再接可从本地断点续读。只想导出一次可用 `sync ./runs`。两种操作都保留车端原件。

| 要做的事 | 在本目录运行 |
|---|---|
| 查车端各轮的记录时段、时长、字节数、封存情况 | `python wired_run.py list` |
| 离线浏览电脑上已归档的轮次 | `python wired_run.py list --local ./runs` |
| 只导出指定 TF 轮次（用实际轮号替换示例） | `python wired_run.py export ./runs --medium tf --run-id 0x1234` |
| 显式删除上述轮次的车端原件 | `python wired_run.py commit ./runs --medium tf --run-id 0x1234` |

例如轮号 `0x1234` 在卡上对应 `GCARCH1/00001234/`。车上用独立清单和分段文件记录。电脑导出后打开 `runs/tf-run-00001234/summary.json` 可查看中文摘要，同目录的 `.bin` 是样本原件，`.wired.json` 是校验回执。字节数为导出原件的精确长度。删除前工具重新读取该原件并校验大小、CRC32 和回执；部分记录另需显式指定 `--allow-partial`。

绝对时刻按北京时间显示。第一次测试前，在同一次上电时连接一次归档工具校时。车端串口命令 `time source` 可检查时钟来源。若显示 `RTC source=LSE calibrated=1`，且备份电池供电正常，主电断开后可保持日历。旧固件已选 LSI 的板子，每次主控复位后应重新校时。缺少可靠日期时显示主控上电后的相对时刻；旧记录缺失的时间和掉电前未经封存的停止时刻均标为未知。无可用卡时，电脑仍可保存当时收到的无线遥测。

### 在电脑上逐样本复盘

在本目录运行 `python sample_decode.py 路径/run-轮号.bin`，可把新版 SLG1 原件解码成 JSON Lines。每个事件占一行，含来源、主控采集时标 `mcu_us`、原始小端载荷 `raw_hex` 和已知类型的解码结果。点阵保留全部 64 个位置和无效值；DTS 的原始距离字须结合量程判断。时标按 32 位微秒计数，跨回绕分析时取模。旧版 64 字节路线记录仍可用 `nrf_run.decode_csv` 解码。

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
| `nrf_term.py` | nRF 遥测终端。默认接收全部主动遥测，支持原始字节保存、显式预置路线启停。 |
| `nrf_msg.py` | nRF 链路消息的打包解包（与固件 `protocol/nrf_msg.c` 同规格，共用金标准向量）；帧层用 `Code/Vision/link/maix_link.py` |
| `nrf_diag.py` | 被动接收流的去重、点阵重组及实时监视。字段见[无线协议](../../Docs/protocols/nrf-link.md)。 |
| `nrf_probe.py` | 有线台架诊断。`tx` 经 COM3 让车端发测试串，PC 无线桥只收；`scan` 做 RPD 信道扫描（T7） |
| `flash.py` | 一条命令：编译 → 进 Bootloader（`reboot boot`，失败时 DTR/RTS）→ 烧录 → Go → 读启动日志，见 `Code/Firmware/README.md` §7.1 |

旧版主动诊断、动作和下载模拟位于 `tests/legacy_radio/`，仅由历史主机测试加载。正式脚本和无线 Link 的业务上行只有预置 START/STOP。

电脑端测试：`.venv\Scripts\python -m pytest tests`。

## Python 环境

```powershell
cd Code/Tools
python -m venv .venv
.venv\Scripts\activate
pip install pyserial numpy matplotlib pyyaml pytest
```

`.venv/` 已被 `.gitignore` 排除，不会提交到仓库。

## 无线监视与保存

在本目录激活虚拟环境后执行。USB 无线桥使用 `nrf_term.py`；通用串口命令行用于主控有线口。普通监视持续到 Ctrl+C，`--seconds` 可限制时间。指定 `--save` 时新建文件，原样保存无线桥交付的串口字节，已有文件会报错。

```powershell
python nrf_term.py --port COM6
python nrf_term.py --port COM6 --seconds 60 --save field-session.bin
```

终端显示三路 DTS、主控状态、路线阶段、结束原因、待归档轮号和 TF 写入状态、航向、8×8 点阵、双编码器、IMU 和健康。未收齐的点阵不会与下一张拼接。断链后会标明数据过期并继续监听。

## 显式操作当前固件内路线

```powershell
python nrf_term.py --port COM6 --start --run-id 0x70000001
python nrf_term.py --port COM6 --stop-run 0x70000001
python nrf_term.py --port COM6 --stop
```

START 可省略轮号，默认采用当前 Unix 秒并在发送前打印。再次确认同一次启动时沿用原轮号。无参 STOP 停止当前轮。收到受理回执后，可重新打开普通监视查看预检、实际运行、结束原因及待归档轮号。历史 64 B v1 车内记录仍可用 `--decode-run FILE.bin` 离线转换。无线保存的数据是实时下行字节，车内原始记录由 COM3 归档。字段与发送预算见 [无线协议](../../Docs/protocols/nrf-link.md)。
