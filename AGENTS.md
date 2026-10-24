# AGENTS.md — 本仓库所有 AI 助手的共同规则

本仓库是 2027 工创赛「智能救援」赛项的团队仓库，4 人协作（机械 1、视觉 1、电控 2），队员使用不同的 AI 工具（Claude Code、Codex、Cursor、Copilot 等）。**本文件是所有 AI 的唯一规则源**；`CLAUDE.md` 只是指向本文件。给人看的完整说明在 [`CONTRIBUTING.md`](CONTRIBUTING.md)。

## 每次会话的工作闭环

1. **先拉**：开始任何工作前执行 `git fetch`；远端有新提交就 `git pull --rebase --autostash`。
2. **定位**：读 [`CONTEXT.md`](CONTEXT.md) 的术语表；按下方「查阅指引」打开与任务相关的文档。
3. **干活**：只改与本次任务相关的文件，按路径 `git add`，不碰别人未提交的改动。
4. **验证**：固件能编译通过、脚本能运行、文档里的数字与来源一致——这是一个工作单元「完成」的标准。
5. **再拉再推**：`git pull --rebase --autostash` → `git push`。一个完整、已验证的工作单元完成就自动提交并推送；用户说「先别推」或要求攒批时除外。
6. **汇报**：在回复里写明 commit hash、推送结果、未完成事项。

## 提交格式

```
<type>: <中文简述>

<可选正文：为什么改、影响范围>

AI-Tool: <Claude Code | Codex | Cursor | Copilot | ...>
```

- `type` 取 `feat` `fix` `docs` `refactor` `test` `chore` `hw`（硬件/接线/引脚）`mech`（机械）之一。
- 有 AI 参与的提交末尾加 `AI-Tool:` 一行；你的工具若规定了额外署名行，放在它之后。
- 一个提交只做一件事。

## 多人纪律（硬性）

- `main` 分支上只做快进式推送：用 `pull --rebase` 同步，保持历史线性；已推送的历史保持原样。禁止 `push --force`、`reset --hard`、`clean -fd`、改写已推送提交。
- rebase 出现冲突，尤其涉及队友的提交时：停下，向用户报告冲突文件与双方改动，由人裁决。
- 跨模块的大改动（同时动固件多个模块、协议、引脚）走短分支 `feat/<简述>` + PR。
- **`.ioc` 与引脚表加锁**：修改 `Code/Firmware/**/*.ioc` 或 `Docs/hardware/pinmap.md` 之前，先确认用户已在群里声明「锁定 .ioc」；改完立即推送并告知解锁。两者必须同一提交内保持一致。CubeMX 生成的代码只写在 `/* USER CODE BEGIN */ … /* USER CODE END */` 之间。
- 入库前检查：密钥、`.env`、虚拟环境、编译产物、厂商资料与大文件（视频、压缩包）一律不入库（见 `.gitignore`）。

## 工程约定

- 目录与文件名用英文；文档正文用中文；代码标识符用英文（`snake_case`，模块前缀如 `motor_`、`imu_`），注释可用中文。
- 文本统一 UTF-8 + LF（`.editorconfig`、`.gitattributes` 已配置）；C 代码按 `.clang-format`。
- 新写的代码放 `Code/`：`Firmware/`（STM32）、`Vision/`（MaixCAM2 MaixPy）、`Tools/`（PC 端上位机/脚本）。其他新文件按 `README.md` 的目录表归位。
- 硬件事实（引脚、电压、电流、波特率、地址）必须有出处：数据手册、原理图或实测记录。查不到就标「待核实」，写进文档时注明来源。
- 重大技术决策写一篇 ADR 到 `Docs/adr/`（编号递增，模板见 `Docs/adr/README.md`）。

## 安全红线（涉及硬件与比赛规则）

- GT-24（nRF24L01P+PA+LNA）供电 3.0–3.6V，超过 3.6V 永久损坏；它的引脚编号与板载 J8 插座**不同**，只能按丝印信号名逐根接线。
- 电脑端打开 COM 口（CH340）前先把 DTR/RTS 设为无效（pyserial：`dtr=False, rts=False` 后再 `open()`），否则会触发主控复位/进入 Bootloader。
- 整车上电时，USB 线只用断 VBUS 的线；ST-Link 只接 SWDIO/SWCLK/GND/NRST，不接其 3.3V 输出。
- 比赛模式（一键启动后）固件拒绝一切人工控制指令，只允许遥测输出——赛题禁止遥控。

## 查阅指引

| 要做的事 | 先读 |
|---|---|
| 理解系统架构、策略、定位 | [`Docs/plan/system-design.md`](Docs/plan/system-design.md) |
| 比赛规则与评分 | [`Docs/rules/summary.md`](Docs/rules/summary.md)（原文 PDF 同目录） |
| 引脚、外设、DMA 分配 | [`Docs/hardware/pinmap.md`](Docs/hardware/pinmap.md) |
| 供电、接线、电流预算 | [`Docs/hardware/power.md`](Docs/hardware/power.md) |
| 器件参数与资料位置 | [`Docs/datasheets/INDEX.md`](Docs/datasheets/INDEX.md) |
| MaixCAM2 ↔ STM32、nRF 通信 | [`Docs/protocols/`](Docs/protocols/) |
| 实测项目与记录表 | [`Docs/tests/measurement-guide.md`](Docs/tests/measurement-guide.md) |
| 为什么这样设计 | [`Docs/adr/`](Docs/adr/) |
| 固件结构与开发流程 | [`Code/Firmware/README.md`](Code/Firmware/README.md) |
