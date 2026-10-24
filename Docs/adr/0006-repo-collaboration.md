# ADR-0006 仓库与多 AI 协作方式

- 状态：已采纳
- 日期：2026-10-25

## 决策
- 私有仓库 `Hujunjie2026/gongchuang-rescue-2027`。原因：任务命题文档雷同会记 0 分、同校外形雷同也会记 0 分，公开仓库有被抄袭的风险。
- 本地克隆到全英文路径（例如 `D:\Projects\gongchuang-rescue-2027`）。原因：CubeMX、CMake、GCC 在中文路径下容易出错。
- `AGENTS.md` 是所有 AI 工具的唯一规则源；`CLAUDE.md`、`GEMINI.md`、`.github/copilot-instructions.md` 都只是指向它。
- 工作流程：先 `pull --rebase` 再干活，完成一个经过验证的工作单元就自动推送；禁止 force push；提交格式为 `<type>: <中文简述>`，末尾加 `AI-Tool:` 行。
- 修改 CubeMX `.ioc` 和引脚表前，要在群里声明加锁，同一时间只有一个人改；`.gitattributes` 把 `.ioc` 设为禁止自动合并。
- 跨模块的大改动走分支 + PR。
- 厂商资料和大文件不进仓库，在 `Docs/datasheets/INDEX.md` 里记录核实过的参数和本地资料位置。
- 暂不使用 Issues 或看板管理任务。
