# 原生质检流水线与嘉立创EDA CLI 调用约束（按需加载）

> 适用时机：执行 Phase 4 验收、调用 Python 原生解析/评分/熔断/Gerber 校验工具，或调用官方 `lceda-pro` CLI 时读取。

## 1. 原生质检与局部修复闭环（P1–P4）

| 阶段 | 输入 | 动作 | 产出 | 中止条件 |
|---|---|---|---|---|
| **P1 读图** | `.eprj3` / `.epru` | `tools/epru_reader.py` 解析为板级图模型，校准内部 `mil` 单位与 `RULE` 单位陷阱 | `board.json` | 解析失败率 > 0 |
| **P2 评分** | `board.json` + `rules/lceda-rules.yaml` | `tools/route_score.py` 逐图元跑判据 + §5.1 走线代价函数（含 `RT-11B` 与 `RT-33`） | `audit.json` + 评审报告 | 命中致命项 |
| **P3 修复** | `audit.json` + DRC 报告 | `tools/drc_triage.py` + `tools/cli_bridge.py` 聚类批修可确定几何问题 | 修改后的 `.eprj3` 工程 | **连续 2 次修复后 DRC 未下降 → 熔断，回滚并出报告** |
| **P4 验收** | 修改后工程 + Gerber | `tools/cli_bridge.py --drc` 无头重铺铜与严格 DRC；重跑 P2 对比分数；`tools/gerber_gate.py` 核验 Gerber 一致性 | `diff.json` + `gerber_gate_report.json` | 分数变差或不一致 → 回滚 |

Gerber 检查不一致时仍会写入 JSON 报告，控制台显示 `[FAIL]`，退出码为 `1`；一致时退出码为 `0`。缺少可选飞针文件不必然导致失败，此时不能声称已验证器件位号（`checks.components.identity_verified: false`）。

## 2. 嘉立创EDA CLI 调用约束与实测陷阱

- **已验证 CLI**：`lceda-pro` 4.1.128（参考路径 `D:\app\lceda-pro\lceda-pro.exe`）。
- **可用子命令**：`doctor` / `open` / `stop` / `session` / `mode` / `invoke` / `functions` / `doc api` / `format validate` / `--mcp`。
- **标准调用入口**：优先直接调用：
  - `python tools/cli_bridge.py --doctor`
  - `python tools/cli_bridge.py --drc <工程.eprj3> --output cli_drc.json`
  - `python tools/cli_bridge.py --doc-search <关键词>`
- **5 项关键实测陷阱（必读）**：
  1. **无头模式激活 PCB 画布**：`lceda-pro open --headless true` 不会自动打开 PCB 标签页，直接调用覆铜或 DRC 会报错「指定的主题消息在对应的画布内没有相关订阅」；必须先轮询 `eda.dmt_Project.getCurrentProjectInfo()` 就绪，再调用 `eda.dmt_EditorControl.openDocument(pcbUuid)` 并等待画布加载完成（`cli_bridge.py` 已内置自动解析与等待）。
  2. **Windows PowerShell UTF-8 与 stdout 陷阱**：PowerShell 直接调用捕获不到 stdout，且 `open` 与 `invoke` 存在 GBK/UTF-8 编码差异，必须先设置 `[Console]::OutputEncoding = [Text.UTF8Encoding]::new($false)` 并通过 `| Out-String` 捕获、按 `bytes` 安全解码（已封装于 `tools/cli_bridge.py`）。
  3. **BETA 覆铜接口容错**：`eda.pcb_PrimitivePour.rebuildAllCopperRegions()` 目前为官方 BETA 接口，脚本内应包裹 `try/catch` 避免个别覆铜状态异常阻断后续严格 DRC。
  4. **格式与单位陷阱**：`open --path` 仅支持 `.eprj` / `.eprj2` / `.eprj3` / `.elib`，**不含 `.epro2`**；工程内部坐标与线宽单位均为 **mil**（`1 mil = 0.0254 mm`），`RULE` 记录键写 `"unit":"mm"` 实存 `mil`，解析时须强制换算。
  5. **会话清理**：无头 `invoke` 完成后务必执行 `session close --session <id> --destroy` 释放后台进程（不关闭用户手动打开的可见窗口）。
