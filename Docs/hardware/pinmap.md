# 引脚与外设分配（STM32F407ZGT6，LQFP144）

> **加锁文件**：修改前先在群里「锁 .ioc」，并与 `.ioc` 在同一提交内保持一致（见 `AGENTS.md`）。
> 版本：v2.1（2026-10-25，DTS6012M 取代 VL53L1X；一键启动改用 KEY0）

## 0. 依据

| 事实 | 来源 |
|---|---|
| 各引脚 FT（5 V 容忍）属性 | `STM32F407数据手册.pdf` Table 7（LQFP144 列）；注 4：FT 在**模拟模式下不耐 5 V** |
| DMA 流/通道映射 | `STM32F4xx中文参考手册.pdf` 表 35（DMA1）、表 36（DMA2） |
| 板载已占用引脚 | `STM32_F4ZG_Pro核心板--原理图-1712M.pdf` |
| 各模块接口/电平 | 见 [`../datasheets/INDEX.md`](../datasheets/INDEX.md) |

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
| PC8–PC12、PD2 | TF 卡 SDIO（D0–D3、CK、CMD） |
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
| DTS6012M 左 | UART4 | PA0 TX / PA1 RX | 3.3 V | 默认 921600（社区驱动库，待官方手册核实） |
| DTS6012M 右 | USART6 | PG14 TX / PG9 RX | 3.3 V | 同上 |
| DTS6012M 后 + BMI323 | I²C1 | PB6 SCL / PB7 SDA | 3.3 V | 400 kHz；DTS 的 I²C 地址需先用 UART 指令设置 |
| BMI323 中断 | EXTI6 / EXTI7 | PF6 / PF7 | 3.3 V | INT1 冲击 / INT2 备用 |
| VL53L7CX（SEN0628） | I²C2 | PB10 SCL / PB11 SDA | 3.3 V | 独占；地址 0x33（可选 0x30–0x33）；**100 kHz**（2026-10-28 从 400 kHz 降下来：SEN0628 板上 SDA/SCL 经 10 kΩ 上拉到 VIN、中间有 2N7002 电平转换（模块原理图），上升时间约 10 kΩ × 100 pF ≈ 1 µs，超过 400 kHz 的 300 ns 上限（UM10204 Table 10），只满足 100 kHz 的 1000 ns；实测 400 kHz 时按 66 ms 周期读 300 次失败 171 次（总线错误），100 kHz 时 300 次全部成功（T13-B）） |
| GT-24（nRF24L01P+PA+LNA） | SPI1 + EXTI8 | PB3 / PB5 / PB4，CE PG6，CSN PG7，IRQ PG8 | 3.3 V | **杜邦线按信号名接，禁止直插 J8** |
| W25Q16 | SPI1 | 片选 PB14 | — | 存放标定数据和参数 |
| TF 卡 | SDIO 4 位 | PC8–PC12、PD2 | — | 比赛全程记录 |
| **一键启动** | GPIO 轮询（≥1 kHz，软件消抖） | **KEY0 PB9** | 3.3 V | 板载按键，按下接 GND，开内部上拉；外壳需留按压孔（ADR-0008） |
| 选边 / 模式 | GPIO 轮询 | KEY1 PB8 | 3.3 V | 板载按键 |
| 电池电压 | ADC1_IN10 | PC0 | 模拟 | 接 D157B 的 ADC 输出（= VIN/11，12.6 V 时为 1.15 V） |
| URB 5V 监测 | ADC1_IN11 | PC1 | 模拟 | 外接 2:1 分压 |
| 状态灯 | GPIO | PF9 / PF10 | — | 板载 LED |
| 32 位微秒时间戳 | TIM2 | — | — | 所有传感器数据统一时间基准 |
| HAL 时基 | TIM6 | — | — | FreeRTOS 占用 SysTick |
| 备用 | — | PF11、PE2–PE4、PF3–PF5、PF12–PF15、PG0–PG5、PG10–PG13、PG15、PD10/PD11/PD14/PD15 等 | — | VL53L1X 取消后空出 PE2–PE4、PF3–PF5 |

**串口已全部用完**：USART1/2/3/6、UART4 已分配；UART5 的引脚（PC12/PD2）被 SDIO 占用。以后如需新增串口设备，可以把 SD 卡改成 1 位模式，或者改用 USB Slave 口的虚拟串口。

## 3. DMA 分配（已对照参考手册排除冲突）

| DMA | 流 | 通道 | 请求 |
|---|---|---|---|
| DMA1 | S0 | 1 | I2C1_RX |
| DMA1 | S1 | 4 | USART3_RX（HWT101） |
| DMA1 | S2 | 4 | UART4_RX（DTS 左） |
| DMA1 | S3 | 7 | I2C2_RX（点阵激光） |
| DMA1 | S5 | 4 | USART2_RX（MaixCAM2） |
| DMA1 | S6 | 4 | USART2_TX（MaixCAM2） |
| DMA2 | S0 | 3 | SPI1_RX |
| DMA2 | S1 | 5 | USART6_RX（DTS 右） |
| DMA2 | S2 | 4 | USART1_RX |
| DMA2 | S3 | 4 | SDIO |
| DMA2 | S5 | 3 | SPI1_TX |
| DMA2 | S7 | 4 | USART1_TX |

其余发送方向（HWT101、DTS 的配置指令）数据量小，用中断方式发送。

## 4. 时钟与波特率提示

- APB1 = 42 MHz（USART2/3、UART4），APB2 = 84 MHz（USART1/6）。
- 921600 波特率在 APB1 上 16 倍过采样，误差约 0.9%，可以接受。也可以给 DTS 发指令改成 460800，误差余量更大。
