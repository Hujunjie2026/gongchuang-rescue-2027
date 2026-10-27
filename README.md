# 智能救援机器人 · 2027 工创赛

第十届中国大学生工程实践与创新能力大赛（2027）· 智能+工程创新赛道 · **智能救援赛项** 参赛队仓库。

> 私有仓库。规则文件：AI 助手看 [`AGENTS.md`](AGENTS.md)，队员看 [`CONTRIBUTING.md`](CONTRIBUTING.md)。

## 项目一句话

一台 ≤1.5 kg、≤300×300×200 mm 的全自主救援机器人：STM32F407 做主控大脑（多传感器融合定位 + 比赛状态机 + 运动控制），MaixCAM2 做双路视觉感知（高位全局相机 + 车头 UVC 补盲），在与对手同场、**不接触对手**的前提下，用夹爪拢取、车头推送的方式把救援目标转运进己方安全区，追求得分最大化。

详见 [`Docs/plan/system-design.md`](Docs/plan/system-design.md)。

## 目录

| 路径 | 内容 |
|---|---|
| `Code/Firmware/` | STM32F407ZGT6 固件（CubeMX + HAL + FreeRTOS + CMake） |
| `Code/Vision/` | MaixCAM2 视觉程序（MaixPy） |
| `Code/Tools/` | PC 端上位机、遥测/调参、数据分析脚本 |
| `Docs/plan/` | 系统方案（`archive/` 为历史版本） |
| `Docs/rules/` | 官方赛题 PDF 与规则要点摘要 |
| `Docs/hardware/` | 引脚分配、供电设计、BOM 与重量预算 |
| `Docs/datasheets/` | 器件资料索引（资料本体不入库） |
| `Docs/protocols/` | 通信协议（MaixCAM2↔STM32、nRF 无线） |
| `Docs/tests/` | 实测指导书与测试记录 |
| `Docs/adr/` | 架构决策记录 |
| `Docs/agents/` | AI 技能使用规范与技能所需配置 |
| `Docs/research/` | 资料调研结果（按需创建） |
| `Mechanical/` | 机械 CAD、STL、加工图 |
| `CONTEXT.md` | 项目术语表（统一叫法） |

## 当前阶段（2026-10）

- [x] 方案评审与关键决策（见 `Docs/adr/`）
- [ ] 实测：功耗、DTS 测距、推力（`Docs/tests/measurement-guide.md`）
- [ ] CubeMX 工程初始化（`Code/Firmware/`）
- [ ] 底盘闭环 → 航向 → 视觉联调 → 状态机
- [ ] 校赛（约 2026-11 下旬）
- [ ] 省赛（2027-03）

## 待定事项

| 事项 | 状态 |
|---|---|
| MaixCAM2 自带锂电池是否违反「只能使用一个电源」 | 待咨询组委会/指导老师 |
| MaixCAM2 满载功耗 → 决定接 URB 还是 D157B 5V | 待实测 |
| 电机限流 1.32 A 是否改为 2.2 A | 待推力实测 |
| USB_24RF 与 GT-24 的无线参数（地址/频道/ACK/分包） | 已实测（`Docs/protocols/nrf-link.md` §2）；场地 4 m 待测 |
| 定制「配电 + 主控底板」PCB | 省赛前再议 |
| 夹爪容量、车速、轮径 | 待机械定稿 |
