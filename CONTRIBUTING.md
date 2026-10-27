# 协作指南（给队员看）

AI 助手遵守的规则在 [`AGENTS.md`](AGENTS.md)，本文是同一套规则的人类版，外加环境搭建步骤。两者冲突时以 `AGENTS.md` 为准，并请顺手修正本文。

## 1. 第一次上手

1. 接受仓库邀请（私有仓库，由 Hujunjie2026 邀请）。
2. **克隆到纯英文路径**——CubeMX、CMake、arm-none-eabi-gcc 在中文或带空格的路径下容易报错：
   ```powershell
   mkdir D:\Projects
   cd D:\Projects
   git clone https://github.com/Hujunjie2026/gongchuang-rescue-2027.git
   ```
3. Git 基本配置（每台电脑一次）：
   ```powershell
   git config --global user.name  "你的GitHub用户名"
   git config --global user.email "你的GitHub邮箱"
   git config --global pull.rebase true
   git config --global rebase.autoStash true
   git config --global core.autocrlf false
   git config --global core.quotepath false   # 中文文件名正常显示
   ```
4. VS Code → File → Open Workspace from File → 选仓库根目录的 `gongchuang.code-workspace`，按提示安装推荐扩展（`.vscode/extensions.json`）：STM32Cube for VS Code、CMake Tools、Cortex-Debug、Python、EditorConfig、clang-format、Claude Code。
5. 元器件资料**不在仓库里**。每人本地保留一份 `元器件资料` 文件夹（与队长 `D:\项目\工创赛\元器件资料` 内容相同），索引见 [`Docs/datasheets/INDEX.md`](Docs/datasheets/INDEX.md)。

## 2. 每天的工作流：先拉 → 干活 → 再拉再推

```powershell
git pull --rebase            # 开工前
# ……修改、编译、测试……
git add <具体文件>            # 只加自己改的文件，不要 git add -A 一把梭
git commit                   # 格式见下
git pull --rebase            # 推之前再拉一次
git push
```

- **完成一个能编译/能运行/已验证的工作单元就推送**，不要攒好几天；也不要推半成品（编译不过的代码）。
- 检查力度按 `AGENTS.md`「验证分级」：只改文档不用编译；纯逻辑跑主机测试；驱动跑台架冒烟测试；只有安全相关改动（电机/舵机输出、比赛模式锁、看门狗、供电接线、`.ioc`）才做完整审查和台架实测。
- 自己的 AI 助手会自动按这个闭环执行；如果你暂时不想让它推，直接告诉它「先别推」。

## 3. 提交信息格式

```
feat: 新增 HWT101 串口 DMA 解析

AI-Tool: Codex
```

| type | 用途 |
|---|---|
| `feat` | 新功能 |
| `fix` | 修 bug |
| `docs` | 文档 |
| `refactor` | 重构（不改行为） |
| `test` | 测试 |
| `chore` | 配置、杂项 |
| `hw` | 引脚、接线、供电、硬件文档 |
| `mech` | 机械结构、CAD |

有 AI 参与就加 `AI-Tool:` 一行，出了问题方便追溯。

## 4. 不能做的事（硬性）

- 不在 `main` 上 `push --force`，不改写已推送的历史，不 `reset --hard` 别人的提交。
- 遇到 rebase 冲突且涉及队友的改动：停下，在群里@对方一起解决，不要自己替对方选。
- 不提交：密码/密钥、`.env`、`.venv`、编译产物（`build/`、`*.elf`、`*.hex`）、视频、压缩包、厂商资料。

## 5. CubeMX `.ioc` 与引脚表加锁

`.ioc` 文件几乎无法合并，两个人同时改必然冲突。因此：

1. 要改 `.ioc` 或 [`Docs/hardware/pinmap.md`](Docs/hardware/pinmap.md) 前，在群里发「**锁 .ioc**」。
2. 改完 → 重新生成代码 → 编译通过 → **同一个提交**里同步更新 `pinmap.md` → 推送。
3. 群里发「**解锁 .ioc**」。
4. 自己的代码只写在 `/* USER CODE BEGIN */ … /* USER CODE END */` 之间，否则重新生成会被覆盖。

## 6. 涉及别人的改动走分支 + PR

改到其他队员负责的目录（`Code/Vision/`、`Mechanical/`），或者改了视觉队员要用的通信协议时（其余改动直接在 `main` 上快进推送）：

```powershell
git switch -c feat/简短描述
# ……
git push -u origin feat/简短描述
```

然后在 GitHub 上开 PR，至少一位电控队员看过再合并（合并方式选 Rebase and merge）。

## 7. 调试方式（重要：防止烧板/复位）

| 场景 | 方式 | 注意 |
|---|---|---|
| 烧录、断点调试 | ST-Link（SWD） | **只接 SWDIO、SWCLK、GND、NRST，不接 ST-Link 的 3.3V**；整车上电时也可以用 |
| 车在场地上跑 | nRF 无线（电脑插 USB_24RF，车上 GT-24） | 比赛模式下固件拒绝控制指令，只发遥测 |
| 桌面调主控板 | USB 线插主控板 COM 口（CH340） | **整车断电**，主控板与整车 5V 断开；或整车上电时只用断 VBUS 的 USB 线 |

- 板子的两个 USB 口（COM 口和 Slave 口）的 5V 都经 500 mA 自恢复保险丝接到板上 5V。整车上电时插普通 USB 线 = 电脑 5V 和车上 5V 并联倒灌。
- 电脑 USB 口只能带主控板本身，**不要**用它给 MaixCAM2、舵机等供电。
- COM 口的 DTR/RTS 接了一键下载电路。上位机程序打开串口前必须先把 DTR、RTS 设为无效（见 `Code/Tools/README.md`），否则打开串口的瞬间主控会复位。

## 8. 注释与 AI 技能

- **注释规则**：共 11 条，写在 [`AGENTS.md`](AGENTS.md)「注释规则」一节。人写代码同样要遵守。要点：每个函数写清楚参数的单位和调用约束；每个逻辑块说明做什么、为什么；寄存器、协议、公式、安全逻辑要逐行注释；不留无注释的魔法数字；改代码同步改注释。
- **AI 技能**：只用 `tdd`、`diagnosing-bugs`、`code-review`、`codebase-design`、`domain-modeling`、`research` 这 6 个，用法见 [`Docs/agents/skills.md`](Docs/agents/skills.md)。

## 9. 文档放哪里

见 [`README.md`](README.md) 的目录表。原则：代码进 `Code/`，文档进 `Docs/` 对应子目录，CAD 进 `Mechanical/`；硬件事实写明来源；重大决策写 ADR。
