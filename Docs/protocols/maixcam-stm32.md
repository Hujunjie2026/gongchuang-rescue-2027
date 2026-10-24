# MaixCAM2 ⇄ STM32 通信协议（草案 v0.1）

> 状态：**草案**。字段和频率会随视觉开发调整。修改本协议属于跨模块改动，需走分支 + PR，并同时更新 C 端和 Python 端的定义。
> 后续计划：把消息定义写成单一的 YAML 文件（放在 `Code/Tools/protocol/`），由它自动生成 C 头文件和 Python 模块，避免两端各写一份而不一致。

## 1. 物理链路

- MaixCAM2 的 USB-C 作为主机接 MIXHUB 上行口，MaixCAM2 通过 MIXHUB 串口 A 访问 STM32 的 USART2（PD5/PD6）。
- MIXHUB 串口 A 的 VO 跳线设为 **3.3 V**。初始波特率 **921600**（8N1），稳定后可以尝试 2 Mbps。PD3/PD4 预留给 CTS/RTS 硬件流控。
- STM32 端用 DMA 循环接收，加上空闲中断（IDLE）判断一帧结束。

## 2. 帧格式（小端序）

| 字段 | 长度 | 说明 |
|---|---|---|
| SOF | 2 | 固定 `0xAA 0x55` |
| ver | 1 | 协议版本，当前为 `0x01` |
| msg_id | 1 | 消息类型，见第 3 节 |
| seq | 1 | 序号，每发一帧自增，用来统计丢帧 |
| len | 2 | payload 的字节数 |
| payload | len | 消息内容 |
| crc16 | 2 | CRC-16/CCITT-FALSE，校验范围从 ver 到 payload 末尾 |

坐标约定：**车体坐标系**，原点在两驱动轮轴线的中点，x 指向车头，y 指向车身左侧，单位 mm；角度单位为 0.01°，逆时针为正。

## 3. 消息

### STM32 → MaixCAM2

| id | 名称 | 频率 | payload |
|---|---|---|---|
| 0x01 | `HEARTBEAT` | 10 Hz | `u32 mcu_us`，`u8 mode`（0 调试 / 1 比赛 / 2 结束），`u8 side`（0 红 / 1 蓝），`u8 start_zone`（1–4） |
| 0x02 | `TIME_SYNC_REQ` | 1 Hz | `u32 mcu_us` |
| 0x03 | `POSE` | 50 Hz | `u32 mcu_us`，`i16 x`，`i16 y`，`i16 theta`（场地坐标系），视觉端可以用来做地标关联 |
| 0x04 | `CONFIG` | 按需发送 | 视觉相关参数（检测阈值、启用哪些类别等），**仅在调试模式下生效** |

### MaixCAM2 → STM32

| id | 名称 | 频率 | payload |
|---|---|---|---|
| 0x81 | `STATUS` | 10 Hz | `u8 cam_main_ok`，`u8 cam_front_ok`，`u8 fps_main`，`u8 fps_front`，`u16 err_flags` |
| 0x82 | `TIME_SYNC_RESP` | 收到请求后立即回复 | `u32 mcu_us`（原样返回），`u32 cam_us`（MaixCAM2 本地时钟） |
| 0x83 | `TARGETS` | 每帧（目标 30 Hz） | `u32 cam_us`（曝光时刻），`u8 n`，然后 n 个目标，每个包含：`u8 cls`，`u8 track_id`，`i16 x`，`i16 y`，`u8 conf`（0–255），`u8 flags` |
| 0x84 | `OPPONENT` | 每帧 | `u32 cam_us`，`u8 valid`，`i16 x`，`i16 y`，`i16 vx`，`i16 vy`（mm/s），`i16 heading`，`u8 conf` |
| 0x85 | `LANDMARKS` | 有检测结果时发送 | `u32 cam_us`，`u8 n`，然后 n 个地标，每个包含：`u8 type`（围栏底线 / 场地角点 / 紫色围栏 / 出发区 / 安全区中心），`i16 x`，`i16 y`，`i16 angle`，`u8 conf` |
| 0x86 | `CLAW_CHECK` | 15–30 Hz（UVC 补盲相机） | `u32 cam_us`，`u8 n_supply`，`u8 n_core`，`u8 n_casualty`，`u8 n_danger`，`u8 n_unknown`，`u8 ahead`（bit0 减速带，bit1 斜坡），`i16 ahead_dist` |

`cls` 的取值：0 普通物资，1 核心物资，2 伤员，3 危险目标，4 对手车，255 无法识别。

## 4. 时间同步

STM32 每秒发一次 `TIME_SYNC_REQ`，MaixCAM2 收到后立即回 `TIME_SYNC_RESP`。STM32 用往返时间的一半估计单程延迟，算出两边时钟的偏移 offset，然后用滑动中位数平滑。之后，视觉结果里的 `cam_us` 换算成 STM32 的时间基准，交给 EKF 做延迟补偿。

## 5. 容错

- CRC 校验错误的帧直接丢弃。用 `seq` 统计丢帧率，并写进遥测。
- 超过 200 ms 没收到任何 MaixCAM2 发来的帧，就判定视觉离线，安全层切换到降级策略（见系统方案第 9 节）。
- 发送端单帧不超过 256 字节。目标太多时，按优先级截断，优先保留危险目标和离车近的目标。
