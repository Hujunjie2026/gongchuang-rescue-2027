# MaixCAM2 ⇄ STM32 通信协议（草案 v0.2）

> 状态：**草案**。字段和频率会随视觉开发调整。修改本协议属于跨模块改动，需走分支 + PR，并同时更新 C 端和 Python 端的定义。
> 后续计划：把消息定义写成单一的 YAML 文件（放在 `Code/Tools/protocol/`），由它自动生成 C 头文件和 Python 模块，避免两端各写一份而不一致。
> 实现：C 端 `Code/Firmware/protocol/maix_link.*`、`maix_msg.*`、`time_sync.*`；Python 端 `Code/Vision/link/`。两端共用金标准测试向量 `Code/Firmware/protocol/vectors/maix_*.txt`。
>
> **v0.2 变更（2026-10-26）**：补齐 v0.1 中 12 处歧义与缺漏，下文标「v0.2 约定」的条目都是这次定下的（用户逐条确认采用建议值）。

## 1. 物理链路

- MaixCAM2 的 USB-C 作为主机接 MIXHUB 上行口，MaixCAM2 通过 MIXHUB 串口 A 访问 STM32 的 USART2（PD5/PD6）。
- MIXHUB 串口 A 的 VO 跳线设为 **3.3 V**。初始波特率 **921600**（8N1），稳定后可以尝试 2 Mbps。PD3/PD4 预留给 CTS/RTS 硬件流控。
- STM32 端用 DMA 循环接收，加上空闲中断（IDLE）判断一帧结束。
- 链路层实测：MIXHUB 串口芯片为 CH342，921600 双向各 100 万字节零丢失（[`../tests/measurement-guide.md`](../tests/measurement-guide.md) T12-A）。

## 2. 帧格式（小端序）

| 字段 | 长度 | 说明 |
|---|---|---|
| SOF | 2 | 固定 `0xAA 0x55`（先发 0xAA） |
| ver | 1 | 协议版本，当前为 `0x01` |
| msg_id | 1 | 消息类型，见第 3 节 |
| seq | 1 | 序号，每发一帧自增，用来统计丢帧 |
| len | 2 | payload 的字节数 |
| payload | len | 消息内容 |
| crc16 | 2 | CRC-16/CCITT-FALSE，校验范围从 ver 到 payload 末尾 |

**v0.2 约定**：
1. **crc16 也是小端**（低字节在前），与其他多字节字段一致。CRC 参数：多项式 0x1021、初值 0xFFFF、不反射、结果不异或；对 "123456789" 的校验值为 0x29B1。
2. **整帧（含 SOF 和 crc16）不超过 256 字节**，即帧开销 9 字节、**len ≤ 247**。接收方遇到 len > 247 视为帧头损坏，丢掉 1 个字节后重新找 SOF。
3. **ver ≠ 0x01** 的帧：CRC 正确也丢弃，计入「版本不符」计数。
4. **seq 的范围**：每个发送方只有**一个**计数器，所有消息共用，每发一帧加 1，255 之后回到 0。接收方按 seq 跳号统计丢帧（与期望序号之差按 8 位无符号计算，差 ≥ 128 视为乱序或重复的旧帧，不计入丢帧）。
5. **未知 msg_id**（CRC 正确）：计数后丢弃，不算坏帧。
6. **len 与消息定义不符**（例如 HEARTBEAT 不是 7 字节、TARGETS 不等于 5 + 8n）：计入「长度不符」计数后丢弃。
7. **payload 按表中字段顺序紧密排列，没有填充字节**，多字节字段一律小端。

坐标约定：**车体坐标系**，原点在两驱动轮轴线的中点，x 指向车头，y 指向车身左侧，单位 mm；角度单位为 0.01°，逆时针为正。**v0.2 约定**：除 POSE 明确为场地坐标系外，MaixCAM2 发出的所有位置、速度、角度（TARGETS、OPPONENT 含 vx/vy 与 heading、LANDMARKS）都是车体坐标系。

## 3. 消息

### STM32 → MaixCAM2

| id | 名称 | 频率 | payload |
|---|---|---|---|
| 0x01 | `HEARTBEAT` | 10 Hz | `u32 mcu_us`，`u8 mode`（0 调试 / 1 比赛 / 2 结束），`u8 side`（0 红 / 1 蓝），`u8 start_zone`（1–4）；共 7 字节 |
| 0x02 | `TIME_SYNC_REQ` | 1 Hz | `u32 mcu_us`；共 4 字节 |
| 0x03 | `POSE` | 50 Hz | `u32 mcu_us`，`i16 x`，`i16 y`，`i16 theta`（场地坐标系），视觉端可以用来做地标关联；共 10 字节 |
| 0x04 | `CONFIG` | 按需发送 | 视觉相关参数（检测阈值、启用哪些类别等），**仅在调试模式下生效**。**v0.2 约定**：payload 格式尚未定义，本阶段两端都不实现，只保留 msg_id（收到时按「未知/未实现」计数丢弃） |

### MaixCAM2 → STM32

| id | 名称 | 频率 | payload |
|---|---|---|---|
| 0x81 | `STATUS` | 10 Hz | `u8 cam_main_ok`，`u8 cam_front_ok`，`u8 fps_main`，`u8 fps_front`，`u16 err_flags`；共 6 字节 |
| 0x82 | `TIME_SYNC_RESP` | 收到请求后立即回复 | `u32 mcu_us`（原样返回），`u32 cam_us`（MaixCAM2 本地时钟）；共 8 字节 |
| 0x83 | `TARGETS` | 每帧（目标 30 Hz） | `u32 cam_us`（曝光时刻），`u8 n`，然后 n 个目标，每个包含：`u8 cls`，`u8 track_id`，`i16 x`，`i16 y`，`u8 conf`（0–255），`u8 flags`；共 5 + 8n 字节 |
| 0x84 | `OPPONENT` | 每帧 | `u32 cam_us`，`u8 valid`，`i16 x`，`i16 y`，`i16 vx`，`i16 vy`（mm/s），`i16 heading`，`u8 conf`；共 16 字节 |
| 0x85 | `LANDMARKS` | 有检测结果时发送 | `u32 cam_us`，`u8 n`，然后 n 个地标，每个包含：`u8 type`，`i16 x`，`i16 y`，`i16 angle`，`u8 conf`；共 5 + 8n 字节 |
| 0x86 | `CLAW_CHECK` | 15–30 Hz（UVC 补盲相机） | `u32 cam_us`，`u8 n_supply`，`u8 n_core`，`u8 n_casualty`，`u8 n_danger`，`u8 n_unknown`，`u8 ahead`（bit0 减速带，bit1 斜坡），`i16 ahead_dist`；共 12 字节 |

`cls` 的取值：0 普通物资，1 核心物资，2 伤员，3 危险目标，4 对手车，255 无法识别。

**v0.2 约定（单位与枚举）**：
- 角度单位都是 0.01°，逆时针为正：OPPONENT `heading`、LANDMARKS `angle`、POSE `theta`。POSE `theta` 取值范围 (−18000, 18000]，即 (−180°, 180°]。
- 距离单位都是 mm：CLAW_CHECK `ahead_dist` 是车头到前方减速带或斜坡的距离；`ahead` 为 0 时 `ahead_dist` 无意义，发 0。
- LANDMARKS `type` 按原文列出的顺序编号：0 围栏底线，1 场地角点，2 紫色围栏，3 出发区，4 安全区中心。`conf` 0–255。
- TARGETS `flags`、STATUS `err_flags`：各位的含义尚未定义，**保留，发送方填 0**，接收方忽略。
- TARGETS、LANDMARKS 的 n：由第 2 节的 len ≤ 247 推出 **n ≤ 30**。

## 4. 时间同步

STM32 每秒发一次 `TIME_SYNC_REQ`，MaixCAM2 收到后立即回 `TIME_SYNC_RESP`。STM32 用往返时间的一半估计单程延迟，算出两边时钟的偏移 offset，然后用滑动中位数平滑。之后，视觉结果里的 `cam_us` 换算成 STM32 的时间基准，交给 EKF 做延迟补偿。

**v0.2 约定**：`TIME_SYNC_RESP.cam_us` 取 MaixCAM2 **收到请求那一刻**的本地时钟（收到后尽快回复）。设 STM32 发请求时刻为 t_req（即帧里的 `mcu_us`）、收到应答时刻为 t_resp（STM32 时钟），则：

- 往返时间 RTT = t_resp − t_req
- 偏移 offset = cam_us − (t_req + RTT / 2)，即「相机时钟 − STM32 时钟」
- 相机时刻换算到 STM32：t_mcu = cam_us − offset

两边时钟都是 u32 µs，约 71.6 分钟回绕一次，所有差值按 32 位无符号相减再解释为有符号数。

## 5. 容错

- CRC 校验错误的帧直接丢弃。用 `seq` 统计丢帧率，并写进遥测。
- 超过 200 ms 没收到任何 MaixCAM2 发来的帧，就判定视觉离线，安全层切换到降级策略（见系统方案第 9 节）。
- 发送端单帧不超过 256 字节（v0.2：含帧头和 CRC）。目标太多时，按优先级截断，优先保留危险目标和离车近的目标。
