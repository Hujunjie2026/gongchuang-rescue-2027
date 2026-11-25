# 器件资料索引

> 厂商资料体积大（有 875 MB 的压缩包、1.3 GB 的视频），而且附有版权声明，所以**不放进仓库**。每个队员本地保留一份 `元器件资料` 文件夹，队长的路径是 `D:\项目\工创赛\元器件资料`，各人内容相同。本表记录每个器件的资料位置和**已经核实过的关键参数**。新增参数时，在「来源」一栏写明出处。

## 主控

**STM32F407ZGT6 核心板（加强版，mcudev）** — 本地路径：`元器件资料/STM32F407ZGT6开发板/STM32F407ZGT6板（加强版）-144P-资料/`

| 参数 | 值 | 来源 |
|---|---|---|
| 供电 | 5V 输入，经板载 AMS1117-3.3 | `STM32_F4ZG_Pro核心板--原理图-1712M.pdf` |
| USB | COM 口（J9）接 CH340，连 USART1；Slave 口（J4）连 PA11/PA12；两个口的 VBUS 都经 R40（500 mA 自恢复保险丝）接到板上 5V | 同上 |
| 一键下载电路 | CH340 的 DTR/RTS 经 Q3/Q4 接 BOOT0 和 RST | 同上 |
| 已占用引脚 | 见 [`../hardware/pinmap.md`](../hardware/pinmap.md) §1 | 同上 |
| FT 引脚 | 数据手册 Table 7；FT 引脚在模拟模式下不耐 5 V（注 4） | `STM32F407数据手册.pdf` |
| DMA 映射 | 参考手册表 35、表 36 | `STM32F4xx中文参考手册.zip` |
| 下载方式 | 出厂程序用 SWD 调试 | `00readme(必读).txt` |

## 电机与驱动

**W25Q16（核心板板载 SPI Flash）**：JEDEC ID EF 40 15（T9）。读写擦指令与时间按 Winbond W25Q16JV 数据手册 Rev H（2019-04-08，[原厂 PDF](https://www.winbond.com/resource-files/w25q16jv%20spi%20revh%2004082019%20plus.pdf)）：§9.1 Instruction Set Table 1 p.20（06h/05h/03h/02h/20h），页 256 B，扇区 4 KB，tPP 典型 0.4 / 最大 3 ms，tSE 典型 45 / 最大 400 ms（§10.6 p.62）。本板芯片后缀待核实。

**WHEELTEC AT8236 驱动模块，子型号 D157B** — 本地路径：`元器件资料/【WHEELTEC】AT8236驱动模块附送资料/…V2.8_2026.07.25/`（资料里有 D107A 和 D157B 两种，**注意区分**）

| 参数 | 值 | 来源 |
|---|---|---|
| VM | 5–15 V（模块）；芯片 5.5–36 V | 使用手册表 4-2-1；AT8236 芯片手册 |
| 电流 | 芯片连续 3 A、峰值 4.5 A；过流保护 6–10 A | AT8236 芯片手册 |
| 限流 | VREF/(10×R_ISEN) = 3.3/(10×0.25) = 1.32 A/每路 | D157B 原理图（R7/R8 = R250）+ 芯片手册 |
| PWM | 0–100 kHz，推荐 10 kHz；IN1/IN2 控制逻辑见手册表 3-1-3 | 使用手册 |
| 板载电源 | 5V：RT8289GSP（5 A）；3.3V：RT9013（500 mA）+ 0.5 A 保险丝；电池分压 VIN/11 接 ADC 口 | D157B 原理图 |
| 保护缺口 | VIN 输入端没有保险丝，也没有防反接 | D157B 原理图 |

**WHEELTEC MG370 直流电机（GMR 编码器版）** — 本地路径：`元器件资料/WHEELTEC 直流电机附送资料/`（三维模型文件夹里只有 MG513，没有 MG370）

| 参数 | 值 | 来源 |
|---|---|---|
| 减速比 / 额定电压 | 1:32 / 12 V | 产品说明手册表 5-1 |
| 空载 / 额定转速 | 300±36 / 260±31 rpm | 同上 |
| 额定 / 堵转电流 | 1.1 A / 6.2 A | 同上 |
| 额定 / 堵转扭矩 | 1.5 / 8.7 kg·cm；额定功率 13 W | 同上 |
| 电机内参 | 电感 11.8 mH，电枢电阻 2.5 Ω，Ke 0.00104 V/rpm，Kt 0.01015 N·m/A | 表 5-2 |
| 编码器 | GMR 500 ppr，供电 3.3–5 V，需要 MCU 硬件编码器接口 | 表 5-3 |

## 执行器

**DS3218MG 舵机**（资料在商品图中，用户提供）

| 参数 | 值 |
|---|---|
| 工作电压 | 4.8–6.8 V |
| 堵转扭矩 / 电流 | 5 V 时 18 kg·cm / 1.8 A；6.8 V 时 21.5 kg·cm / 2.6 A |
| 待机电流 | 4 mA（5 V） |
| 转速 | 0.16 s/60°（5 V） |
| 控制信号 | PWM 50–330 Hz，500–2500 µs，中位 1500 µs，信号电平 3.3–5 V |
| 重量 / 尺寸 | 60 g / 40×20×40.5 mm |

## 传感器

| 器件 | 关键参数 | 来源 / 本地资料 |
|---|---|---|
| **DTS6012M**（右、左、后三只） | 0.2–20 m，厂家产品页标称近距精度 ±6 cm；本车供电 3.3 V。UART 921600 bit/s，默认 100 fps，可选 50/100/250 fps，测量帧 23 字节。I²C 默认七位地址 0x51，测试寄存器 0x03 读值 0x3B。实车距离误差待 T3 测定 | [厂家参数](https://www.polarisic.com/product/parameter/index125.html)、[DTS6012M 用户手册 §9–11](https://www.siman.asia/uploadfile/202412/593cccfce77c384.pdf) |
| **SEN0628**（VL53L7CX + RP2040） | 8×8 测点；20–3500 mm；15–60 Hz；视场角 60°×60°（对角 90°）；精度 ±11 mm（≤200 mm）、±5%（>200 mm）；3.3–5 V，<80 mA；I²C 地址 0x30–0x33（驱动库默认 0x33）；UART 固定 115200；两种接口都是命令/应答式包协议（帧头 0x55）；状态字节 0xFF = 未就绪要轮询，ALLData 为 N×N 个 uint16 小端（mm），设模式后库等 5 s（库 commit 058db6ca，驱动 `devices/sen0628_calc.h`） | [DFRobot wiki](https://wiki.dfrobot.com/sen0628/)、[DFRobot_MatrixLidar](https://github.com/DFRobot/DFRobot_MatrixLidar)；本地 `元器件资料/VL53L7CX点阵激光传感器/` |
| **BMI323 Gravity**（SEN0692） | 3.3–5 V，3.1 mA；用硬件开关切换 I²C 或 UART，切换后需重启生效；UART 为 Modbus RTU（默认 9600）；I²C 默认 0x4A，可选 0x4B–0x4D；板上有一颗 MCU 中转，传感器原生 ODR 最高 6400 Hz；有 INT 引脚。**I²C 寄存器是 DFRobot 自定义表**（地址 16 位小端，VID 0x3343、PID 6、ACC_X 0x0010 起 6 个 int16）；实测写地址后要等 ≥ 1 ms 才读到新数据（T13）；实测 FW 0x1000 | [DFRobot wiki](https://wiki.dfrobot.com/sen0692/)、[DFRobot_Multi_DOF_IMU](https://github.com/DFRobot/DFRobot_Multi_DOF_IMU) |
| **HWT101** | 供电 **3.3 V 最小 / 5 V 典型 / 5 V 最大**，5 V 时 9.5 mA（本车用 5 V，power.md §2.2）；陀螺量程 ±400 °/s；启动 ≤ 1000 ms；航向上电归零；UART 4800–230400，**默认波特率两处矛盾**：规格书 115200、寄存器表 BAUD 默认 0x0002 = 9600（驱动两个都试）；输出 0.2–500 Hz（默认 10 Hz，RRATE 0x0B = 200 Hz）。串口帧 11 字节 0x55 \| 类型 \| 4 × int16 小端 \| 和校验；0x52 = 0 \| 原始 Wz \| 校准后 Wz \| 0，0x53 = 0 \| 0 \| Yaw \| 版本号；角速度 × 2000/32768 °/s，角度 × 180/32768°；写 FF AA 寄存器 低 高（先解锁 69 88 B5，后保存 00 00 00）；手动零偏 FF AA A6 01/04 00（不需解锁）；航向清零 CALIYAW 0x76 | 维特官方语雀文档（资料清单在本地 `元器件资料/HWT101Z轴传感器/HWT101产品资料.txt`；语雀链接后加 `/markdown?plain=true&linebreak=false&anchor=false` 才能取到全文）：规格书 wumwnr/docs/sgc4nf、串口协议 wumwnr/ltst03/seuiba；解析与命令 `protocol/hwt101_parse.c`，驱动 `devices/hwt101.c`（待实测） |
| ~~VL53L1X（AD19-08J）~~ 已弃用 | 全视场 27°，ROI 最小 15°；I²C 上拉到 VIN；长距模式在强环境光下只能测 73 cm | 本地 `元器件资料/VL53L1X激光传感器/` |

## 视觉与通信

| 器件 | 关键参数 | 来源 |
|---|---|---|
| **MaixCAM2** | 供电：**USB-C 或 5V 引脚，3.7–5 V**；仅用电池时为 3.7–4.2 V（官方引脚图 v1.0）。USB-C（USB 2.0）支持 Device 和 Host 模式，支持 USB 摄像头。PMOD 引出 UART0–4、I²C、SPI。NPU 3.2 TOPS@INT8。功耗**未公布** | [官方引脚图](https://github.com/sipeed/sipeed_wiki/blob/main/docs/hardware/zh/maixcam/maixcam2.md)（maixcam2_pins.jpg）|
| **MIXHUB Lite** | 3 个下行 USB 口，每口独立限流 1 A；**2 个 9 线串口**（A/B），电平由 VO 跳线设定（1.5–5 V）；橙色供电口建议 5V ≥2 A；有防倒灌，供电口的电流不会流向上行口；串口的 5V 引脚是 USB 5V 的**输出**；串口芯片为 WCH **CH342** 双串口（USB VID:PID 1A86:55D2，Windows 显示 USB-Enhanced-SERIAL-A/B），921600 双向零差错 | 本地 `元器件资料/MIXHUB Lite USB HUB扩展器/README.txt` 及图片；芯片型号与 921600：2026-10-25 实测（[`../tests/measurement-guide.md`](../tests/measurement-guide.md) T12-A） |
| **GT-24**（nRF24L01P+PA+LNA） | 供电 3.0–3.6 V（**>3.6 V 永久损坏**），要求供电能力 >250 mA；发射峰值约 115 mA；SPI 最高 10 MHz；每包 1–32 字节；引脚编号 1 VCC、2 CE、3 CSN、4 SCK、5 MOSI、6 MISO、7 IRQ、8 GND（**和 J8 插座不同**） | 本地 `元器件资料/NRF24L01P+PA+LNA无线模块/` |
| **USB_24RF Ver3.1**（PC 端） | nRF24L01+ 加 RFX2401C 功放（最大 22 dBm）；内部有协议转换 MCU 和 USB 转串口芯片（本机为 CH340）；默认 115200；用 AT 指令设置，掉电保存。`AT?` 回读：115200、地址 11 22 33 44 55、2.400 GHz（已改 2.476）、16 位 CRC、0 dBm、2 Mbps、LNA 开。实测：Enhanced ShockBurst（自动应答）、静态 32 字节包、第 0 字节 = 有效长度 1..31、串口数据按 31 字节分包 | 商品详情页（用户提供）；`AT?` 回读与实测见 [`../protocols/nrf-link.md`](../protocols/nrf-link.md) §2、[`../tests/measurement-guide.md`](../tests/measurement-guide.md) T7；AT 指令格式线索：<https://www.philipzucker.com/usb-nrf24l01/>（第三方博客，`AT?`、`AT+FREQ` 已实物验证） |

## 电源

见 [`../hardware/power.md`](../hardware/power.md) §2。本地电池资料：`元器件资料/电池/`。

| 器件 | 关键参数 | 来源 / 本地资料 |
|---|---|---|
| **GOD6-18S3V3A3**（GODSEND，3.3V 传感器电源） | 输入 9–36 V；3.3 V / 6 W（额定 1.82 A，推算）；±2%；纹波 ≥10% 负载 50/100 mVp-p（典型/最大），≤10% 负载 5%Vo；欠压保护 5–9 V；启动过冲 ≤10%Vo；过压保护 120–200%Vo；引脚 1 −Vin、2 +Vin、3 +Vout、4 NC、5 GND、6 CTRL；25.4 × 25.4 × 11 mm，15 g | 本地 `元器件资料/GOD6隔离电源/`（系列参数表、引脚定义图，以实物标签为准）；整理见 power.md §2.1 |

## 赛事规则

赛事规则文件放在仓库里：[`../rules/`](../rules/)。
