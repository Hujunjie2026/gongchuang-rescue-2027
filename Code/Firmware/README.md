# Firmware — STM32F407ZGT6

工具链：**STM32CubeMX**（生成 CMake 工程）+ **STM32Cube for VS Code** 扩展 + arm-none-eabi-gcc + ST-Link。框架为 HAL + FreeRTOS（CMSIS-RTOS v2）。

## 1. 建工程（只做一次，由持有 .ioc 锁的人来做）

1. 在群里发「锁 .ioc」。
2. 打开 CubeMX，选芯片 STM32F407ZGTx。工程名用 `rescue_fw`，保存在本目录，生成的 `.ioc` 路径为 `Code/Firmware/rescue_fw.ioc`。
3. 时钟：HSE 8 MHz，SYSCLK 168 MHz，APB1 42 MHz，APB2 84 MHz。
4. SYS → Debug 选 **Serial Wire**；Timebase Source 选 **TIM6**（SysTick 留给 FreeRTOS）。
5. 按 [`../../Docs/hardware/pinmap.md`](../../Docs/hardware/pinmap.md) 逐项配置外设、引脚和 DMA。编码器所在引脚不要配置成模拟模式。
6. Middleware → FREERTOS → CMSIS_V2。
7. Project Manager → Toolchain 选 **CMake**；勾选"为每个外设生成独立的 .c/.h 文件"。
8. 生成代码，确认能编译通过后提交（`chore: 初始化 CubeMX 工程`），然后在群里发「解锁 .ioc」。

## 2. 目录约定（生成工程后）

```
Code/Firmware/
├─ rescue_fw.ioc              # 加锁文件
├─ CMakeLists.txt             # CubeMX 生成；我方源码在 USER 区块里加入
├─ Core/ Drivers/ Middlewares/  # CubeMX 生成，只在 USER CODE 区块内修改
├─ app/                       # FreeRTOS 任务入口：ctrl / safety / est / sensors / vision_link / strategy / telemetry / logger / cli
├─ bsp/                       # 对 HAL 的薄封装：时间戳、串口 DMA+IDLE、I²C 总线恢复、PWM
├─ drivers/                   # 每个器件一个模块：hwt101、dts6012m、bmi323、sen0628、gt24、at8236、ds3218、w25q16
├─ estimation/                # 里程计、EKF、运动状态判定器（纯 C，不依赖 HAL）
├─ control/                   # PID、轨迹规划（纯 C）
├─ strategy/                  # 状态机、目标选择、对手预测（纯 C）
├─ safety/                    # 安全反射、看门狗、比赛模式锁
├─ protocol/                  # MaixCAM2 和 nRF 的帧编解码（纯 C）
└─ tests/                     # 纯逻辑模块的电脑端单元测试：Unity 框架 + 主机 gcc + CMake/ctest
```

规则：`estimation/ control/ strategy/ protocol/` 里的代码不能 `#include` 任何 HAL 头文件，这样才能在 PC 上测试。

## 3. 电脑端单元测试（配合 `tdd` 技能）

- 测试框架：[Unity](https://github.com/ThrowTheSwitch/Unity)，把 `unity.c`/`unity.h`/`unity_internals.h` 放进 `tests/vendor/unity/`。
- `tests/CMakeLists.txt` 是一个独立的主机工程，只编译 `estimation/ control/ strategy/ protocol/` 和驱动里的纯解析函数，不链接 HAL。
- 运行方式：
  ```powershell
  cmake -S Code/Firmware/tests -B build-tests
  cmake --build build-tests
  ctest --test-dir build-tests --output-on-failure
  ```
- 测哪些 seam 先和用户确认，见 `Docs/agents/skills.md` 第 1 节。

## 4. 任务与频率

见 [`../../Docs/plan/system-design.md`](../../Docs/plan/system-design.md) 第 10 节。

## 5. 命名

- 文件和函数统一用 `模块_动作`，例如 `hwt101_parse_frame()`、`ekf_predict()`。
- 宏和常量全大写，例如 `DTS_FRAME_LEN`；类型名以 `_t` 结尾。
- 物理量在变量名里带单位后缀：`dist_mm`、`yaw_cdeg`（0.01°）、`t_us`。
