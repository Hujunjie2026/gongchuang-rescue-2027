# 引脚与外设分配（STM32F407ZGT6，LQFP144）

> **加锁文件**：修改前先在群里「锁 .ioc」，并与 `.ioc` 在同一提交内保持一致（见 `AGENTS.md`）。
> 版本：v2.3（2026-11-26，板载 TF 四位 SDIO、双向 DMA 及 KEY1 停车）

## 0. 依据

| 事实 | 来源 |
|---|---|
| 各引脚 FT（5 V 容忍）属性 | `STM32F407数据手册.pdf` Table 7（LQFP144 列）；注 4：FT 在**模拟模式下不耐 5 V** |
| DMA 流/通道映射 | `STM32F4xx中文参考手册.pdf` 表 35（DMA1）、表 36（DMA2） |
| 板载已占用引脚 | `STM32_F4ZG_Pro核心板--原理图-1712M.pdf` |
| TF 卡座和实体键 | 同一原理图第 1 页「TF-SD 存储卡座」U5、PR2/PR3 及「用户自定义按键」K0/K1；SDIO 复用及 IRQ 见 [CubeMX 配置](../../Code/Firmware/Firmware.ioc) |
| 各模块接口/电平 | 见 [`../datasheets/INDEX.md`](../datasheets/INDEX.md) |
| 三个 DTS 的方向、引脚及主控端串口参数 | 2026-11-25 队内指定的配置，见 [Firmware.ioc](../../Code/Firmware/Firmware.ioc)；待上板验证 |
| DTS 模组针号、上电模式选择、内部上拉和串口格式 | [派欧 DTS6012M 用户手册 §5、§8、§9.1](https://www.paioutech.com/uploadfile/202503/face46b272f73f2.pdf) |

## 1. 开发板固定占用（不可挪作他用）

| 引脚 | 板载功能 |
|---|---|
| PA9 / PA10 | USART1 ↔ CH340（COM 口 MiniUSB，经 10 kΩ 串联） |
| PA11 / PA12 | USB OTG FS ↔ Slave 口 MiniUSB |
| PA13 / PA14 | SWD（SWDIO / SWCLK） |
| PB3 / PB4 / PB5 | SPI1 SCK / MISO / MOSI → W25Q16、J8 NRF 插座（**PB3 被占 → SWO 不可用**） |
| PB14 | W25Q16 片选 F_CS |
| PG6 / PG7 / PG8 | J8：NRF_CE / NRF_CS / NRF_IRQ |
| PB8 / PB9 | KEY1 / KEY0（按键到 GND） |
| PA0 | WK_UP 按键（原理图：按下接 **3V3**）；PA0 用作 UART4_TX 后，**不要按这个键** |
| PF9 / PF10 | LED0 / LED1 |
| PC8 / PC9 / PC10 / PC11 / PC12 / PD2 | 板载 U5 的 SDIO D0 / D1 / D2 / D3 / CK / CMD，AF12 |
| PB2 | BOOT1（10 kΩ 下拉） |
| PC14/PC15、PH0/PH1 | 32.768 kHz、8 MHz 晶振 |

LCD（FSMC）、外扩 SRAM（未焊）、DCMI 摄像头接口不使用，其引脚可自由分配。

## 2. 分配表

| 功能 | 外设 | 引脚 | 电平 | 备注 |
|---|---|---|---|---|
| 电机 AIN1 / AIN2 / BIN1 / BIN2 | TIM1 CH1–CH4 | PE9 / PE11 / PE13 / PE14 | 3.3 V | 10 kHz（AT8236 厂家推荐，允许 0–100 kHz） |
| 编码器 A | TIM3 编码器模式 | PA6 / PA7 | **5 V** | FT；禁止配置为模拟模式 |
| 编码器 B | TIM4 编码器模式 | PD12 / PD13 | **5 V** | FT；同上 |
| 夹爪舵机 DS3218MG | TIM9 CH1 | PE5 | 3.3 V | 50 Hz，500–2500 µs；舵机信号 3.3–5 V 均可 |
| 备用舵机 | TIM9 CH2 | PE6 | 3.3 V | 预留 |
| PC 调试 / CLI | USART1 | PA9 TX / PA10 RX | — | 板载 CH340；**DTR/RTS 接复位与 BOOT0** |
| MaixCAM2 链路 | USART2 | PD5 TX / PD6 RX（预留 PD3 CTS / PD4 RTS） | 3.3 V | 经 MIXHUB 串口 A；MIXHUB 的 VO 跳线设为 3.3 V |
| HWT101 | USART3 | PD8 TX / PD9 RX | **5 V**（D157B 5V 排针；PD8/PD9 为 FT 引脚，power.md §2.2） | 最高 500 Hz；本车设 200 Hz；默认波特率 115200 或 9600（资料矛盾，驱动两个都试） |
| DTS6012M 右 | UART4 | PA0 TX → Pin4 RX；PA1 RX ← Pin3 TX | 3.3 V | Pin5 上电前接 GND 选 UART，Pin6 与主控共地。921600 baud，8N1，RX 循环 DMA。勿按 PA0 上的 WK_UP |
| DTS6012M 左 | USART6 | PG14 TX → Pin4 RX；PG9 RX ← Pin3 TX | 3.3 V | Pin5 上电前接 GND 选 UART，Pin6 与主控共地。921600 baud，8N1，RX 循环 DMA |
| DTS6012M 后 | 软件 I²C | PF3 SCL ↔ Pin4 SCL；PF4 SDA ↔ Pin3 SDA | 3.3 V | Pin5 上电时悬空选 I²C（也可经 4.7 kΩ 上拉），Pin6 与主控共地。PF3/PF4 开漏、无内部上拉，初始化先写高释放。模组 Pin3/4 各有 2.2 kΩ 上拉，无需另加 |
| BMI323 | I²C1 | PB6 SCL / PB7 SDA | 3.3 V | 400 kHz |
| BMI323 中断 | EXTI6 / EXTI7 | PF6 / PF7 | 3.3 V | INT1 冲击 / INT2 备用 |
| VL53L7CX（SEN0628） | I²C2 | PB10 SCL / PB11 SDA | 3.3 V | 独占；地址 0x33（可选 0x30–0x33）；**100 kHz**（2026-10-28 从 400 kHz 降下来：SEN0628 板上 SDA/SCL 经 10 kΩ 上拉到 VIN、中间有 2N7002 电平转换（模块原理图），上升时间约 10 kΩ × 100 pF ≈ 1 µs，超过 400 kHz 的 300 ns 上限（UM10204 Table 10），只满足 100 kHz 的 1000 ns；实测 400 kHz 时按 66 ms 周期读 300 次失败 171 次（总线错误），100 kHz 时 300 次全部成功（T13-B）） |
| GT-24（nRF24L01P+PA+LNA） | SPI1 + EXTI8 | PB3 / PB5 / PB4，CE PG6，CSN PG7，IRQ PG8 | 3.3 V | **杜邦线按信号名接，禁止直插 J8** |
| W25Q16 | SPI1 | 片选 PB14 | — | 存放标定数据和参数 |
| TF 卡 | SDIO 4 位 + DMA | PC8–PC11 D0–D3，PC12 CK，PD2 CMD | 3.3 V | 板内已接线。任务按需识卡；U5 脚 2 为 CD/DAT3，四位模式作 D3。脚 9 的 SD_NC 经 PR3 上拉，原理图未连 MCU，软件以卡命令应答判断介质 |
| **一键启动** | GPIO 轮询（≥1 kHz，软件消抖） | **KEY0 PB9** | 3.3 V | 板载按键，按下接 GND，开内部上拉；外壳需留按压孔（ADR-0008） |
| 优先停止 | GPIO 输入上拉，1 ms 轮询 | KEY1 PB8（亦引至 J3-2） | 3.3 V | K1 按下接地，首次采到低电平撤驱动；按住期间禁止启动，稳定松开 30 ms 后解除 |
| 电池电压 | ADC1_IN10 | PC0 | 模拟 | 接 D157B 的 ADC 输出（= VIN/11，12.6 V 时为 1.15 V） |
| URB 5V 监测 | ADC1_IN11 | PC1 | 模拟 | 外接 2:1 分压 |
| 状态灯 | GPIO | PF9 / PF10 | — | 板载 LED |
| 32 位微秒时间戳 | TIM2 | — | — | 所有传感器数据统一时间基准 |
| HAL 时基 | TIM6 | — | — | FreeRTOS 占用 SysTick |
| 备用 | — | PF11、PE2–PE4、PF5、PF12–PF15、PG0–PG5、PG10–PG13、PG15、PD10/PD11/PD14/PD15 等 | — | VL53L1X 取消后空出 PE2–PE4、PF5 |

三只 DTS 的 Pin1（3V3_LASER）和 Pin2（3V3）都接 3.3 V，Pin6 接与主控共用的 GND。右、左模组的 Pin5 可就近接各自的 Pin6；上电选中 UART 后 Pin5 无运行功能。后模组上电选中 I²C 后，Pin5 是每帧测量完成的高脉冲输出，本车悬空并轮询距离寄存器。[模组手册 §5、§8](https://www.siman.asia/uploadfile/202412/593cccfce77c384.pdf)

USART1/2/3/6、UART4 已分配。UART5 的 PC12/PD2 是 SDIO 的时钟和命令线，切到一位 SD 总线仍须保留这两脚。

## 3. DMA 分配（已对照参考手册排除冲突）

| DMA | 流 | 通道 | 请求 |
|---|---|---|---|
| DMA1 | S0 | 1 | I2C1_RX 预留，当前未启用 |
| DMA1 | S1 | 4 | USART3_RX（HWT101） |
| DMA1 | S2 | 4 | UART4_RX（DTS 右） |
| DMA1 | S3 | 7 | I2C2_RX 预留，当前未启用 |
| DMA1 | S5 | 4 | USART2_RX（MaixCAM2） |
| DMA1 | S6 | 4 | USART2_TX（MaixCAM2） |
| DMA2 | S0 | 3 | SPI1_RX 预留，当前未启用 |
| DMA2 | S1 | 5 | USART6_RX（DTS 左） |
| DMA2 | S2 | 4 | USART1_RX |
| DMA2 | S3 | 4 | SDIO_RX，外设至内存 |
| DMA2 | S5 | 3 | SPI1_TX 预留，当前未启用 |
| DMA2 | S6 | 4 | SDIO_TX，内存至外设 |
| DMA2 | S7 | 4 | USART1_TX |

UART4、USART6 及各自 RX DMA 流的抢占优先级均为 5，子优先级为 0。其余发送方向（HWT101、DTS 的配置指令）数据量小，用中断方式发送。

SDIO、DMA2 Stream3/6 三个 IRQ 的抢占/子优先级均为 5/0，符合本工程 FreeRTOS 的 FromISR 优先级边界 5。两路 DMA 均按 32 位传输，启用 FIFO、全满阈值及 INCR4 突发；BSP 使用普通 SRAM 中字对齐的扇区缓存，CCM 不可供 DMA 访问。

## 4. 时钟与波特率提示

- APB1 = 42 MHz（USART2/3、UART4），APB2 = 84 MHz（USART1/6）。
- HSE 8 MHz ÷ M4 × N168 = VCO 336 MHz；P2 得 CPU/HCLK 168 MHz，Q7 得 SDIO 内核 48 MHz。识卡时 HAL 用一位、CLKDIV=118，卡时钟 400 kHz；正常传输用四位、CLKDIV=2，卡时钟 12 MHz。时钟为配置推算值，尚待插卡实测。
- 921600 波特率在 APB1 上 16 倍过采样，误差约 0.9%，可以接受。也可以给 DTS 发指令改成 460800，误差余量更大。
