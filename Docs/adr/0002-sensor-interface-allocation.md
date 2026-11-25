# ADR-0002 传感器接口按数据形式分配

- 状态：已采纳（2026-11-25 按装车引脚修订）
- 日期：2026-10-24

## 背景
团队希望尽量多用 UART。但 F407 一共只有 6 路串口：USART1 已接板载 CH340，UART5 的引脚被 SD 卡占用。另外，各传感器在不同接口下的实际吞吐量差别很大。

## 决策
- **主动推送型**设备走 UART：MaixCAM2（USART2）、HWT101（USART3）、DTS 右（UART4）、DTS 左（USART6）。
- **命令 / 寄存器型**设备走 I²C：点阵激光 SEN0628 独占 I2C2；BMI323 独占 I2C1。2026-11-25 确认 PB6/PB7 无法分线，后侧 DTS 改用独立 PF3 SCL / PF4 SDA 软件 I²C。
- 后方 DTS 走 I²C：串口已经用完，而 HWT101 是最关键的航向来源，必须占一路串口；三个 DTS 里后方那个的冗余作用最小。

## 依据
- SEN0628 的 UART 固定 115200，一帧 8×8 约 12 ms；I²C 400 kHz 只要约 3 ms（DFRobot 参数和驱动库）。
- BMI323 Gravity 板的 UART 是 Modbus RTU，默认 9600，比 I²C 慢（DFRobot_Multi_DOF_IMU 源码）。
- DTS6012M 在开始测量后以 921600 bit/s 周期发送 23 字节测量帧，适合用 UART + DMA 接收。见[器件手册及厂家参数](../datasheets/INDEX.md)。

## 后果
- 6 路串口全部用完。以后要加串口设备，可以把 SD 卡改成 1 位模式，或者改用 USB Slave 口的虚拟串口。
- 后侧 DTS 使用手册默认七位地址 0x51，模块沿用出厂地址即可；该总线掉线时 BMI323 仍可独立通信。
