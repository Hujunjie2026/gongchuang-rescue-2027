# Firmware — STM32F407ZGT6

工具链：**STM32CubeMX**（生成 CMake 工程）+ **STM32Cube for VS Code** 扩展 + arm-none-eabi-gcc + ST-Link。框架为 HAL + FreeRTOS（CMSIS-RTOS v2）。

## 1. 建工程（只做一次，由持有 .ioc 锁的人来做）

> 原则：**分批配置**。第一批只配"现在已经接上的硬件"（板载 LED/按键、COM 口、SPI1 上的 GT-24 和 W25Q16），先跑通再说；其余外设等对应硬件接好后，按 [`pinmap.md`](../../Docs/hardware/pinmap.md) 一批一批加，每批都要先锁 .ioc。
> CubeMX 用 6.x 版（F4 系列用 6.x，不用 CubeMX2）。

### 1.1 新建

1. 在群里发「锁 .ioc」。
2. CubeMX → File → New Project → MCU/MPU Selector 里搜 `STM32F407ZG`，选 **STM32F407ZGTx** → Start Project。

### 1.2 Pinout & Configuration（第一批）

| 位置 | 设置 |
|---|---|
| System Core → RCC | High Speed Clock (HSE) = **Crystal/Ceramic Resonator**；LSE 先不开 |
| System Core → SYS | Debug = **Serial Wire**；Timebase Source = **TIM6** |
| PF9 / PF10 | GPIO_Output，User Label 填 `LED0` / `LED1`，**GPIO output level = High**（原理图：LED 阳极接 3V3，输出低电平才亮，所以初始高电平 = 灭） |
| PB9 / PB8 | GPIO_Input，User Label 填 `KEY0` / `KEY1`，**Pull-up**（按键按下接 GND） |
| PB14 | GPIO_Output，`F_CS`（W25Q16 片选），初始 High，Speed = High |
| PG6 | GPIO_Output，`NRF_CE`，初始 **Low** |
| PG7 | GPIO_Output，`NRF_CSN`，初始 **High**，Speed = High |
| PG8 | GPIO_EXTI8，`NRF_IRQ`，GPIO mode 选 **External Interrupt Mode with Falling edge trigger detection**（默认是 Rising，**一定要改**），Pull-up |
| Connectivity → USART1 | Mode = Asynchronous；115200、8 位、无校验、1 停止位；引脚保持 PA9/PA10。DMA Settings：Add **USART1_RX → DMA2 Stream 2，Mode = Circular**；Add **USART1_TX → DMA2 Stream 7，Normal**。NVIC：勾 USART1 global interrupt |
| Connectivity → SPI1 | Mode = Full-Duplex Master，Hardware NSS = Disable。**引脚改到 PB3/PB4/PB5**：在芯片图上点 PB3 选 SPI1_SCK、PB4 选 SPI1_MISO、PB5 选 SPI1_MOSI（CubeMX 默认用 PA5/PA6/PA7，PA6/PA7 我们要留给编码器）。参数：8 Bits、MSB First、**Prescaler = 16（5.25 MBits/s）**、CPOL = Low、CPHA = 1 Edge |
| Timers → TIM2 | Clock Source = Internal Clock；**Prescaler = 83**、Counter Period = **4294967295**（84 MHz ÷ 84 = 1 MHz，即 1 µs 计一次的 32 位时间戳） |
| Middleware → FREERTOS | Interface = **CMSIS_V2**。Config parameters：TOTAL_HEAP_SIZE = **32768**。Advanced settings：USE_NEWLIB_REENTRANT = **Enabled**。默认任务先保留 |
| System Core → NVIC | 勾选 USART1、DMA2 Stream2、DMA2 Stream7、EXTI line[9:5] 这几行的 **Uses FreeRTOS functions**，Preemption Priority 设为 **5**（必须 ≥ 5，否则在中断里调用 FreeRTOS 函数会出错；CubeMX 会自动把 0 改成 5） |

### 1.3 Clock Configuration

先把左侧 HSE 的 Input frequency 从默认的 25 改成 **8**（板载晶振 Y2 = 8 MHz），PLL Source Mux 选 HSE，System Clock Mux 选 PLLCLK，再在 HCLK 框里输入 **168** 回车，CubeMX 会自动求解（实际结果 /M = 4、×N = 168、/P = 2）。核对：**HCLK 168 MHz**，**APB1 /4（42 MHz，定时器 84 MHz）**，**APB2 /2（84 MHz，定时器 168 MHz）**。

「48MHz clocks」和 /Q 在没启用 USB/SDIO/RNG 时是灰色的，不用管；以后配 SDIO 时把 **/Q 改成 7**（336 ÷ 7 = 48 MHz）。

### 1.4 Project Manager

| 位置 | 设置 |
|---|---|
| Project → Project Name | **`Firmware`** |
| Project → Project Location | **`D:\Projects\gongchuang-rescue-2027\Code`**（这样生成的工程正好就是本目录，`.ioc` 是 `Code/Firmware/Firmware.ioc`） |
| Project → Toolchain / IDE | **CMake** |
| Project → Linker Settings | Minimum Stack Size = 0x800（其余默认） |
| Code Generator | ✓ Copy only the necessary library files；✓ Generate peripheral initialization as a pair of '.c/.h' files per peripheral；✓ Keep User Code when re-generating；✓ Delete previously generated files when not re-generated |

点 **GENERATE CODE**。

### 1.5 第一次编译与提交

1. 按第 6 节在 VS Code 里编译通过。
2. 提交 `.ioc` 和生成的全部文件（`Core/`、`Drivers/`、`Middlewares/`、`cmake/`、`CMakeLists.txt`、`CMakePresets.json`、启动文件、`.ld`），`build/` 已被忽略：
   ```powershell
   git add Code/Firmware
   git commit -m "chore: 初始化 CubeMX 工程（第一批外设）"
   git pull --rebase
   git push
   ```
3. 在群里发「解锁 .ioc」。

### 1.6 第二批：底盘台架（电机 PWM、编码器、电池电压，2026-10-25）

引脚以 [`pinmap.md`](../../Docs/hardware/pinmap.md) v2.1 为准，本批没有改引脚表。已有配置（时钟树、FreeRTOS、USART1、SPI1、TIM2、TIM6、各 GPIO）保持不变。

| 位置 | 设置 | 依据 |
|---|---|---|
| Timers → TIM1 | Channel1–4 = **PWM Generation CHx**，引脚 **PE9 / PE11 / PE13 / PE14**（CubeMX 默认是 PA8–PA11，要在芯片图上点选）。Prescaler = **0**，Counter Period = **16799**，四路 Pulse = 0。不开互补输出（CHxN），Dead Time = 0 | 定时器时钟 168 MHz（APB2 ×2）÷ 16800 = **10 kHz**，AT8236 厂家推荐值（pinmap §2）；AT8236 芯片内部自带死区，典型 250 ns（芯片手册 p.4 电气特性 tDEAD、p.6「死区时间」） |
| Timers → TIM3 | Combined Channels = **Encoder Mode**，引脚 **PA6 / PA7**；Encoder Mode = **TI1 and TI2**（4 倍频）；Prescaler = 0，Counter Period = 65535；IC1/IC2 Input Filter = **6** | 滤波推算见下 |
| Timers → TIM4 | 同 TIM3，引脚 **PD12 / PD13**（CubeMX 默认是 PB6/PB7，要点选） | 同上 |
| Analog → ADC1 | 只勾 **IN10**（PC0）；Clock Prescaler = **PCLK2 / 4**；12 位；Scan / Continuous / DMA 全部关闭；软件触发；Rank 1 Sampling Time = **480 Cycles**。IN11（PC1）本批不配（分压电阻还没装） | 见下 |

**编码器输入滤波（ICxF = 6）**：MG370 空载最高 300 + 36 = 336 rpm（[`INDEX.md`](../../Docs/datasheets/INDEX.md)，产品说明手册表 5-1），× 减速比 32 = 电机轴 10752 rpm = 179.2 r/s，× 500 ppr（表 5-3）≈ **89.6 kHz/相**，一个周期 11.2 µs；A、B 两相共 4 个边沿，4 倍频后相邻边沿最小间隔约 **2.8 µs**。TIM3/TIM4 时钟 84 MHz（APB1 ×2），CKD = 1 分频，所以 fDTS = 84 MHz。ICxF = 0110 表示采样频率 fDTS/4 = 21 MHz、连续 N = 6 次相同才确认电平（参考手册 §15.4.7 TIMx_CCMR1，中文版 p.434），滤波延迟 6 ÷ 21 MHz ≈ **0.29 µs**，约为 2.8 µs 的 1/10：比这短的毛刺（电机 PWM 开关沿耦合到杜邦线上的干扰）被滤掉，正常边沿不会丢。再往上一档（0111，0.38 µs）余量开始变小，档位越高越容易在最高转速、两相相位不均时丢计数。

**编码器引脚绝对不能配成 Analog**：PA6/PA7/PD12/PD13 是 FT 引脚，接 5 V 编码器信号；FT 引脚在模拟模式下不耐 5 V（数据手册 Table 7 注 4）。

**ADC**：PCLK2 = 84 MHz，CubeMX 默认 /2 = 42 MHz，超过数据手册 Table 67 的 fADC 上限 36 MHz（VDDA 2.4–3.6 V），所以改成 /4 = 21 MHz。分压器 R9 10k / R1 1k（D157B 原理图），源阻抗 10k∥1k ≈ 0.91 kΩ；采样 480 周期 = 22.9 µs，一次转换（含 12 周期量化）约 23.4 µs，远大于所需。没有给 ADC 分配 DMA（pinmap §3），用轮询读取。

### 1.7 用 CubeMX 命令行重新生成代码（不开图形界面）

改完 `.ioc` 后可以用命令行生成，效果和点 GENERATE CODE 一样（[官方 CLI 文档](https://dev.st.com/stm32cube-docs/stm32cubemx/6.18.0/en/docs/markup/CubeMX_CLI.html)）：

1. 关掉 CubeMX 图形界面。在仓库外建一个脚本文件，例如 `gen.txt`，内容三行（路径换成你的）：
   ```
   config load "D:/Projects/gongchuang-rescue-2027/Code/Firmware/Firmware.ioc"
   project generate
   exit
   ```
2. 在 CubeMX 安装目录（带 `STM32CubeMX.exe` 和 `jre\` 的那一层）执行：`jre\bin\java -jar STM32CubeMX.exe -q <gen.txt 的路径>`。
3. 不要执行 login，不要让它下载或更新软件包；本工程用本地已有的 `STM32Cube FW_F4 V1.28.3`。
4. 生成后看 `git diff --ignore-cr-at-eol`：CubeMX 写出的是 CRLF，`.gitattributes` 提交时会转回 LF，换行差异不算改动。CubeMX 会把 `.ioc` 重新排序保存（第一次用 6.18.1 命令行保存时还追加了一行 `rtos.0.ip=FREERTOS`），都属正常；要确认原有条目一条没丢。
5. 链接脚本 `STM32F407xx_FLASH.ld` 里有我方添加的 `.noinit` 段（§7.1 的 Bootloader 请求标志用），这个文件没有 USER CODE 区：重新生成后确认 `.noinit` 段还在，丢了就从 git 历史里恢复。第三批生成时 CubeMX 重写了这个文件，但内容只改了换行符，`.noinit` 还在（2026-10-25）。

### 1.8 第三批：串口、I²C、舵机 PWM、独立看门狗（2026-10-25）

引脚和 DMA 以 [`pinmap.md`](../../Docs/hardware/pinmap.md) v2.1 §2、§3 为准，本批没有改引脚表。BMI323 的 INT1/INT2 暂时没接（模块没焊排针），**PF6/PF7 本批不配置**，保持未使用。

| 位置 | 设置 | 依据 / 理由 |
|---|---|---|
| Connectivity → USART2 | Asynchronous，PD5 TX / PD6 RX，**921600** 8N1。DMA：USART2_RX → **DMA1 Stream5（Ch4）Circular**，USART2_TX → **DMA1 Stream6（Ch4）Normal**。NVIC：USART2 global interrupt | MaixCAM2 链路（协议 §1）。APB1 42 MHz、16 倍过采样：USARTDIV = 42 MHz /（16 × 921600）= 2.848，取 2 + 14/16 = 2.875 → 实际 913043 bit/s，误差 −0.93%（pinmap §4） |
| Connectivity → USART3 | Asynchronous，PD8 TX / PD9 RX，115200 8N1。DMA：USART3_RX → **DMA1 Stream1（Ch4）Circular**；TX 用中断。NVIC：USART3 global interrupt | HWT101 默认 115200 |
| Connectivity → I2C1 / I2C2 | I2C1 PB6 SCL / PB7 SDA，I2C2 PB10 SCL / PB11 SDA；**Fast Mode 400 kHz**，Duty 2（I2C2 于 2026-10-28 改为 **Standard 100 kHz**，原因见 pinmap.md §2）；**不开 DMA**，NVIC 勾 event 和 error 中断 | 不开 DMA 的理由（用户 2026-10-25 同意）：单次传输短（BMI323G 每样本约 12 B，SEN0628 8×8 一帧约 130 B，400 kHz 下约 3 ms），中断方式已经不忙等；F4 的 I²C（v1）配 DMA 要处理收尾字节 NACK/STOP 的时序，收益只有约 1–2% CPU。pinmap §3 给 I2C1_RX / I2C2_RX 分配的 DMA1 S0 / S3 保留不动，以后 CPU 不够再开 |
| Timers → TIM9 | CH1 = PWM Generation CH1（**PE5**），CH2 = PWM Generation CH2（**PE6**）；Prescaler = **167**，Counter Period = **19999**，Pulse = 0 | 定时器时钟 168 MHz（APB2 ×2）÷ 168 = 1 MHz（1 µs/计数），÷ 20000 = **50 Hz**；Pulse = 0 → 上电不输出脉冲，舵机不动 |
| System Core → IWDG | Activated；Prescaler = **32**，Reload = **1499** | 超时 T = 32 × 1500 / fLSI；fLSI 17 / 32 / 47 kHz（数据手册 Table 35）→ **2.82 / 1.50 / 1.02 s**。标称 1.5 s 由用户 2026-10-25 同意：最短 1.02 s 要容得下 W25Q16 扇区擦除等阻塞操作（W25Q16JV 手册 Rev H p.62：tSE 最大 400 ms，满足），最长 2.82 s 远小于 15 s 规则和安全层 5 s 判定。生成代码在 `MX_IWDG_Init` 里立即启动看门狗，USER CODE 区加了调试冻结（`__HAL_DBGMCU_FREEZE_IWDG`） |
| NVIC | USART2、USART3、I2C1/2 EV/ER、DMA1 Stream1/5/6 的 Preemption Priority 全部 **5** | 这些中断都会调用 FreeRTOS API，优先级数值必须 ≥ 5（configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY） |

生成代码顺带在 `SystemClock_Config` 里打开了 LSI（`RCC_OSCILLATORTYPE_LSI`，IWDG 的时钟源），PLL 和各总线分频没有变。

**IWDG 与烧录**：喂狗由 safety 任务负责（`safety/wdg_monitor.h`，见 §8「看门狗」）。实测在看门狗运行时用 §7.1 的 `reboot boot` 烧录（编程约 16 s，是超时的 10 倍）仍然成功，说明软件复位后 IWDG 已停，进入 Bootloader 不会被看门狗打断。前提是选项字节 WDG_SW 为出厂默认的「软件看门狗」；如果改成硬件看门狗，上电即启动、复位也停不下来，这个流程就不成立。

## 2. 目录约定（生成工程后）

```
Code/Firmware/
├─ Firmware.ioc               # 加锁文件
├─ CMakeLists.txt             # CubeMX 生成；我方源码在 USER 区块里加入
├─ Core/ Drivers/ Middlewares/  # CubeMX 生成，只在 USER CODE 区块内修改
├─ app/                       # FreeRTOS 任务入口：ctrl / safety / est / sensors / vision_link / strategy / telemetry / logger / cli
├─ bsp/                       # 对 HAL 的薄封装：时间戳、串口 DMA+IDLE、I²C 总线恢复、PWM
├─ devices/                   # 每个器件一个模块：hwt101、dts6012m、bmi323、sen0628、nrf24（GT-24）、at8236、ds3218、w25q16
├─ estimation/                # 里程计、EKF、运动状态判定器（纯 C，不依赖 HAL）
├─ control/                   # PID、轨迹规划（纯 C）
├─ strategy/                  # 状态机、目标选择、对手预测（纯 C）
├─ safety/                    # 安全反射、看门狗、比赛模式锁
├─ protocol/                  # MaixCAM2 和 nRF 的帧编解码（纯 C）
└─ tests/                     # 纯逻辑模块的电脑端单元测试：Unity 框架 + 主机 gcc + CMake/ctest
```

规则：`estimation/ control/ strategy/ protocol/` 里的代码不能 `#include` 任何 HAL 头文件，这样才能在 PC 上测试。

器件驱动目录叫 `devices/` 而不叫 `drivers/`：Windows 文件名不区分大小写，`drivers/` 会和 CubeMX 的 `Drivers/`（HAL、CMSIS）变成同一个文件夹。

## 3. 电脑端单元测试（配合 `tdd` 技能）

- 测试框架：[Unity](https://github.com/ThrowTheSwitch/Unity)，把 `unity.c`/`unity.h`/`unity_internals.h` 放进 `tests/vendor/unity/`。
- `tests/CMakeLists.txt` 是一个独立的主机工程，只编译 `estimation/ control/ strategy/ protocol/` 和驱动里的纯解析函数，不链接 HAL。
- 运行方式（在仓库根目录；需要主机 gcc，例如 MSYS2 ucrt64 的 gcc，以及 STM32Cube 扩展自带的 CMake 和 Ninja）：
  ```powershell
  cmake -S Code/Firmware/tests -B Code/Firmware/build/tests -G Ninja -DCMAKE_C_COMPILER=gcc
  cmake --build Code/Firmware/build/tests
  ctest --test-dir Code/Firmware/build/tests --output-on-failure
  ```
  构建目录放在 `Code/Firmware/build/` 下，已被 `.gitignore` 排除。
- 目前已有的测试：`test_nrf_msg`（nRF 消息打包解包、无线包长度字节、上行把关，向量 `protocol/vectors/nrf_msgs.txt` 与 Python 共用）、`test_cli`（命令行参数拆分、命令匹配、把关函数、十六进制参数）、`test_match_lock`（一键启动消抖、比赛模式命令白名单、nRF 把关）、`test_line_asm`（串口字节流切行）、`test_motor_calc`（电机占空比 → TIM1 比较值）、`test_encoder_calc`（编码器 16 位回绕增量、计数 → rpm）、`test_battery_calc`（ADC → 电池电压）、`test_crc16`（CRC-16/CCITT-FALSE）、`test_loop_pkt`（串口回环测试包编码与解析）、`test_maix_link`（MaixCAM2 帧编码与解析，解析器场景读 `protocol/vectors/maix_parse.txt`，与 Python 端共用）、`test_maix_msg`（各消息打包解包）、`test_time_sync`（时钟偏移估计）。
- 金标准测试向量放在 `protocol/vectors/`，C 测试和 `Code/Tools/tests/` 的 Python 测试共用同一份文件。
- 驱动里能在电脑上测的纯计算放在单独的 `*_calc.c`（不 include HAL），HAL 适配层（`motor.c`、`encoder.c`、`battery.c`）走台架实测。
- 测哪些 seam 先和用户确认，见 `Docs/agents/skills.md` 第 1 节。

## 4. 任务与频率

见 [`../../Docs/plan/system-design.md`](../../Docs/plan/system-design.md) 第 10 节。

## 5. 命名

- 文件和函数统一用 `模块_动作`，例如 `hwt101_parse_frame()`、`ekf_predict()`。
- 宏和常量全大写，例如 `DTS_FRAME_LEN`；类型名以 `_t` 结尾。
- 物理量在变量名里带单位后缀：`dist_mm`、`yaw_cdeg`（0.01°）、`t_us`。

## 6. VS Code 里编译、烧录、调试

**扩展**：STM32CubeIDE for Visual Studio Code（ID `stmicroelectronics.stm32-vscode-extension`，旧名 STM32 VS Code Extension）。3.x 版不用另外装 STM32CubeCLT，扩展自带的 Bundle Manager 会自动下载 GCC、CMake、Ninja、ST-Link GDB Server。

1. VS Code → File → Open Workspace from File → 打开仓库根目录的 **`gongchuang.code-workspace`**（同时打开"仓库根目录"和"Code/Firmware"两个文件夹，前者给 Claude Code 用，后者给 STM32 扩展用）。
2. 右下角弹出"是否将检测到的 CMake 工程配置为 STM32Cube 工程"→ 点 **Yes**。如果没弹出，就在 STM32Cube 侧栏的 Key Actions 里点 **Setup STM32Cube project(s)**。
3. Project Setup 页 Board/Device 填 **STM32F407ZGTx** → Configure。第一次会自动下载工具链，稍等。
4. 选 **Debug** 预设 → 点左下角 **Build**。
5. 烧录 / 调试：左侧"运行和调试" → 选 **STM32Cube: STM32 Launch STLink GDB Server** → F5。想把调试配置给全队共用，就生成 `launch.json` 后提交 `Code/Firmware/.vscode/launch.json`。

**ST-Link 接线**（核心板 J1，20 针 JTAG 口，原理图已核对）：

| ST-Link | J1 引脚 |
|---|---|
| SWDIO | 7（TMS/PA13） |
| SWCLK | 9（TCK/PA14） |
| GND | 4（偶数针都是 GND） |
| NRST | 15（nSRST） |
| VTref（仅官方 ST-LINK 需要，只做电压检测） | 1（Vref = 3V3） |

**不要接**山寨 ST-Link V2 的 3.3V 或 5V 输出脚，否则会和板子自身的电源互相倒灌（见 AGENTS.md 安全红线）。

## 7. 没有 ST-Link 时：通过 COM 口（串口 Bootloader）烧录

### 7.1 一条命令烧录：`Code/Tools/flash.py`（推荐，免接 BOOT0）

在仓库根目录（先激活 `Code/Tools/.venv`）：

```powershell
python Code/Tools/flash.py               # 自动找 CH340 串口 → 编译 → 进 Bootloader → 烧录校验 → Go → 打印启动日志
python Code/Tools/flash.py --port COM3 --no-build
```

脚本按以下顺序进入系统 Bootloader（用户 2026-10-25 选定「b 为主、a 备用」）：

1. **主路**：给运行中的固件发 `reboot boot`。固件在 `.noinit` RAM 写一个标志后软件复位，`main()` 第一句 `sysboot_early()` 在任何外设和 IWDG 初始化之前检查到标志，就跳到系统存储器 0x1FFF 0000（参考手册中文版 §2.4，见 [`bsp/sysboot.h`](bsp/sysboot.h)）。不依赖 DTR/RTS。
2. **备用**：固件没响应（第一次烧、程序崩溃、旧固件没有 `reboot`）时，脚本用 DTR/RTS 时序经一键下载电路进 Bootloader。

烧完用 Bootloader 的 Go 命令（`-g 0x08000000`）启动。应用发现自己是被 Go 启动的（SYSCFG_MEMRMP.MEM_MODE = 01，系统 Flash 还映射在 0 地址），会再软件复位一次，从干净的复位态运行。所以用 Go 启动时 **BOOT0 必须为低**：§7.2 手动方法里接在 3.3V 的 BOOT0 线没拔就用 `-g`，应用自复位后又会进 Bootloader（这时拔线再按复位即可）。待核实：Go 之后 MEM_MODE 是否确实为 01（第 7 项启动时打印复位原因后确认）。

2026-10-25 实测：主路连续 4 次、备用路线 2 次，全部烧录校验成功并看到启动日志。

**一键下载电路：原理图推导与实测不一致（待核实）**

原理图（`STM32_F4ZG_Pro核心板--原理图-1712M.pdf`「USB接口转串口TTL」）：Q4 基极经 R38 10k 接 CH340 DTR#（13 脚）、发射极接 RTS#（14 脚）、集电极经 R37 10k 上拉并经 D4 接 RST；Q3 基极经 R39 10k 接 RTS#、集电极接 3V3、发射极接 BOOT0（射极跟随）。按 CH340 的 DTR#/RTS# 低电平有效推导，应当是「DTR# 高、RTS# 低」时复位，BOOT0 跟随 RTS#。

本机实测（Windows CH340 驱动，pyserial 的布尔值 True = 有效）：

| 序列 | 结果 |
|---|---|
| rts=True → dtr=True → rts=False → dtr=False | 进 Bootloader（0x7F 回 0x79），3/3 |
| rts=True → 释放 | 复位进应用，3/3 |
| dtr=True → 释放 | 不复位 |
| 打开串口时 dtr=False、rts=False（空闲） | 不复位，BOOT0 为低 |
| `STM32_Programmer_CLI -c … rts=high dtr=low`（已在 Bootloader 中） | 连接失败（板子被复位）；`low/low`、`high/high`、`rts=low dtr=high`、不传都能连接（2026-10-26，各 1 次） |

`flash.py` 调用 CLI 时显式传 `rts=low dtr=low`（参数名出自 `STM32_Programmer_CLI --help` v2.23.0 的「UART port optional parameters」），等同上表的空闲状态，不依赖 CLI 默认值。

即「rts 有效、dtr 无效」时复位，复位释放时 dtr 有效则进 Bootloader，与上面的推导**正好两路都反、且 DTR/RTS 互换**。原因未确认（板子版本与原理图不同，或驱动行为，厂家文档也提到 CH340 驱动会影响 DTR/RTS），要用万用表量 CH340 13、14 脚才能定论。所以 DTR/RTS 只作备用路线；队友电脑上备用路线失效时，用主路或下面的手动方法。

### 7.2 手动方法（固件没响应、备用路线也失败时）

依据：板子资料《F407ZG 升级版串口下载问题.pdf》。CH340 驱动版本可能会误触发 DTR/RTS，导致自动下载电路工作不稳定，所以厂家建议**手动进入 Bootloader**：

1. 用杜邦线把板子上的 **BOOT0（丝印 BT0 / B0）短接到 3.3V**。
2. 按一下板子上的 **复位键**（或者重新上电），芯片就进入串口下载模式。
3. 烧录工具二选一：
   - **STM32CubeProgrammer（官方，支持命令行，Claude Code 可以直接调用）**：
     `STM32_Programmer_CLI -c port=COM5 br=115200 rts=low dtr=low -w build/Debug/Firmware.hex -v`（COM 号以设备管理器里显示的为准）
   - **FlyMcu**（厂家示例用的工具）：选中 hex 文件，下拉框选 **「不使用 RTS 和 DTR」**，波特率 115200（失败就调低），点「开始编程」。
4. 烧完后**拔掉 BOOT0 的杜邦线**（板上 BOOT0 有下拉，拔掉即为低电平），**拔线之后**再按一次复位，程序开始运行，LED0 以 1 Hz 闪烁。
   - 复位后 LED0 不闪、串口也没有输出：多半是复位那一刻 BOOT0 还是高电平，芯片又进了 Bootloader（2026-10-25 实测踩过）。确认线已经完全断开，或者干脆把 BOOT0 接到 GND，再按复位。
5. 用串口工具或 `Code/Tools` 里的脚本打开 COM 口查看输出。**打开前先把 DTR、RTS 设为无效**，否则会触发复位电路。

## 8. 上电自检固件 v0（命令行）

烧进板子后用来证明主控、串口、FreeRTOS、SPI1、W25Q16、GT-24 都正常。实测记录见 [`../../Docs/tests/measurement-guide.md`](../../Docs/tests/measurement-guide.md) T9。

**上电流程**：打印一行启动信息（版本号、编译时间）→ 等 150 ms（大于 nRF24L01+ 上电复位时间 100 ms，数据手册 §5.7 Table 14）→ 自动执行一次 `selftest` → 进入命令行。

**看板子**：LED0 以 1 Hz 闪烁表示固件在跑（调试模式），2 Hz 闪烁表示已进入比赛模式；LED1 常亮表示最近一次自检有失败项。

**命令**（USART1，115200 8N1，`\r`、`\n`、`\r\n` 都算行结束，不回显；推荐用 `Code/Tools/serial_term.py`）：

| 命令 | 作用 |
|---|---|
| `help` | 列出全部命令 |
| `ver` | 版本号和编译时间 |
| `uptime` | 上电以来的时间（由 TIM2 微秒时间戳计算，64 位，不回绕） |
| `selftest` | 重新自检，逐项输出 PASS/FAIL 和读到的数值；同时把 LED 交还自动控制 |
| `led <0\|1> <on\|off>` | 手动点亮/熄灭 LED；手动状态保持到下一次 `selftest` 或复位 |
| `motor <a\|b> <duty> <ms>` | **台架调试用**：电机 A/B 按占空比 duty（‰，−300..300）转 ms 毫秒（1..3000）后自动滑行停车；命令立即返回 |
| `stop` | 两路电机立即滑行，取消定时 |
| `enc` | 两路编码器上电以来的累计计数，以及最近 100 ms 的输出轴转速（rpm，每转 500 × 4 × 32 = 64000 计数） |
| `bat` | 电池电压（V）和 ADC 原始值（D157B 分压 VIN/11 → PC0） |
| `uart loop <2\|3> <bytes> <rounds>` | **台架调试用**：串口双向 CRC 包压力测试，结果一行 key=value；USART2 配合 `Code/Tools/uart_loop.py`，USART3 用 PD8↔PD9 自环（Docs/tests/measurement-guide.md T12-A） |
| `vlink [on\|off\|reset]` | MaixCAM2 链路（vision_link 任务，USART2）的统计：帧、丢帧、各消息计数、往返延迟、时钟偏移；`off` 把 USART2 让给 `uart loop 2`（T12-B） |
| `reboot [boot]` | 软件复位；带 `boot` 时进入系统 Bootloader（`flash.py` 用，见 §7.1） |
| `nrf [on\|off\|reset\|burst\|cfg\|scan\|listen\|send\|reg ...]` | nRF 链路（telemetry 任务）统计；`on/off` 开关链路，`burst <ms>` 吞吐量测试；`cfg/scan/listen/send/reg` 是直接操作 GT-24 的实验命令，要先 `nrf off`。子命令说明见 [`app/nrf_cmd.h`](app/nrf_cmd.h)，链路见 [`nrf-link.md`](../../Docs/protocols/nrf-link.md)、实测 T7 |
| `i2c [scan\|lines\|xfer ...]` | I²C1/I²C2 统计（成功、NACK、总线错误、超时、恢复次数、最近错误码、SCL/SDA 电平）；`scan <1\|2>` 扫地址；`lines <1\|2>` 接线诊断（逐根拉低看读回）；`xfer <1\|2> <addr> <hex\|-> <delay_ms> <rdlen>` 写→等→读。说明见 [`app/i2c_cmd.h`](app/i2c_cmd.h) |
| `imu [noise <n>]` | BMI323（imu 任务）状态、统计、最新一帧（mg、mdps）；`noise <n>` 连续取 n 个样本打印每轴均值 / 标准差（T13） |
| `tof [noise <n>]` | SEN0628（tof 任务）状态、统计、最新 8×8 帧（mm）；`noise <n>` 打印每个测点的标准差表和均值表（T13） |
| `top [ms]` | 各任务 CPU 占用（统计窗口默认 1000 ms）、栈余量最小值、堆余量、复位原因、看门狗复位次数（T15） |
| `wdg [test]` | 各被监视任务距上次报到的毫秒数、复位原因、上一轮卡死的任务；`test` 打开永不报到的假任务，约 0.5 s 后停止喂狗、1–3 s 内复位（验证看门狗链路） |
| `param [set <id> <v> \| save \| load \| defaults]` | 可调参数表（编号见 nrf-link.md §4）：列表、改内存值（立即生效）、写 W25Q16（两个 4 KB 扇区轮流写，掉电不丢旧值）、重新读、恢复默认 |
| `mode [match]` | 显示运行模式（比赛模式还显示一键启动以来的毫秒数）；`mode match` 不经 KEY0 进入比赛模式，**只用于台架测试比赛模式锁**，比赛时只用 KEY0 |

**电机安全**（第二批起，详见 [`devices/motor.h`](devices/motor.h)）：
- 上电默认两路电机滑行（AT8236 IN1 = IN2 = 0），自检不驱动电机。
- `motor` 的到时停车由 TIM6 时基中断（1 ms）完成，不依赖命令行任务：任务卡死时电机照样按时停下。Error_Handler 和 HardFault 里也会先停车。
- 占空比和时长超出上限时直接拒绝，不钳位。
- 比赛模式下命令行只放行只读命令，见下面「比赛模式锁」。

**比赛模式锁**（`safety/match_lock.h`，`app/safety_task.h`；实测 [`measurement-guide.md`](../../Docs/tests/measurement-guide.md) T14）：
- 一键启动 = KEY0（PB9）：上电后先稳定松开 200 ms 才「上膛」，然后按下 ≥ 30 ms、**松开** ≥ 30 ms 时进入比赛模式。在松手时启动，启动那一刻手已经离开车身（赛题：启动后不得触碰作品）；上电时按着或按键卡死都不会误启动。safety 任务 1 kHz 轮询。
- 比赛模式只能由复位退出。进入时：两路电机滑行并从此拒绝 `motor`（驱动层 `motor_lock_manual`）、重新打开 MaixCAM2 链路；HEARTBEAT 的 mode 字段变为 1。
- 命令行把关是「先查、后执行」，刚好在两者之间切换模式时，执行点自己兜底：电机驱动拒绝人工指令、`vision_link_enable(false)` 被忽略、心跳任务在比赛模式下不理会 `led` 的手动状态、`uart loop` 每包检查并中止。
- 命令行白名单（其余一律回复 `denied: …`）：`help` `ver` `uptime` `bat` 以及不带参数的 `mode` `vlink` `nrf` `i2c` `imu` `tof` `top` `wdg` `param`。
- nRF 上行消息只处理 `PING`，其余丢弃（[`nrf-link.md`](../../Docs/protocols/nrf-link.md) §6）；链路不能被关闭，进入比赛模式时会被重新打开。`enc` 也被拒绝：它会取走编码器增量，比赛中归控制任务。
- 比赛模式下 `reboot boot` 被拒绝，`flash.py` 会自动改走 DTR/RTS 备用路线（§7.1）；也可以按复位键回到调试模式再烧。

**I²C 传感器**（`app/sensors.h`；实测 T13）：传感器由 GOD6 供电，先插 USB 再开 D157B 时比主控晚约 100 ms 上电。imu / tof 任务初始化失败不算故障，每 500 ms 重试（连续 10 次失败后改为 10 s 一次），在线后连续 5 次读失败回到重试；状态变化时打印 `[imu] …` / `[tof] …` 一行。总线超时或总线错误时 `bsp/i2c_bus.c` 自动恢复总线（9 个 SCL 时钟 + STOP + 重新初始化）。

**看门狗**（`safety/wdg_monitor.h`、`app/safety_task.c`）：safety 任务每 100 ms 检查一次，telemetry、vision_link、imu、heartbeat 都在 1 s 内、tof 在 2 s 内报到过才喂 IWDG；有任务超时就停止喂狗，IWDG 在 1.02–2.82 s 后复位。卡死的任务名先写进 `.noinit`，复位后启动信息打印 `reset=iwdg iwdg_resets=N stalled=<任务>`。命令行任务不受监视（`nrf scan`、`imu noise` 等实验命令会长时间阻塞）。

**参数**（`app/params.h`、`protocol/param_blob.h`）：上电后命令行任务在自检前从 W25Q16 最后两个扇区读回参数（`[params] loaded from flash` / `using defaults`）；`PARAM_SET`（nRF）和 `param set` 只改内存，`param save` 才写 Flash。

**自检项与判定标准**：

| 项目 | 做法 | 通过条件 | 依据 |
|---|---|---|---|
| TIM2 1 MHz | 用 10 个系统节拍（10 ms）量 TIM2 走了多少 | 10000 ± 200 µs | 本文 §1.2 TIM2 Prescaler = 83 |
| W25Q16 | 读 JEDEC ID（指令 0x9F） | EF 40 15（W25Q16）或 EF 30 15（W25X16，待核实） | 原理图丝印 W25Q16/W25X16；实测 T9 |
| nRF24 CONFIG | 读寄存器 0x00 | 0x08 | nRF24L01+ 手册 Table 28 |
| nRF24 STATUS | 读寄存器 0x07 | 0x0E | Table 28 |
| nRF24 TX_ADDR | 写入 A5 5A C3 3C 96 再读回；然后写回默认值再读回 | 读回一致；恢复后为 E7 E7 E7 E7 E7 | Table 20、Table 28 |

全程 CE 保持低电平，GT-24 不会发射（手册 Table 15）。主控软件复位（`reboot`、烧录后 Go）时 GT-24 不掉电、还保留着链路配置，所以自检先把 CONFIG、中断标志、FIFO 恢复成复位状态再比对。
telemetry 任务配置射频之后再执行 `selftest`，nRF 一项改为只读检查（CONFIG 的 PWR_UP 为 1、STATUS 保留位为 0、TX_ADDR 等于链路地址），不打断链路。
