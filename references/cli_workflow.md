# 原生质检流水线与嘉立创EDA CLI 调用约束（按需加载）

> 适用时机：执行 Phase 4 验收、调用 Python 原生解析/评分/熔断/Gerber 校验工具，或调用官方 `lceda-pro` CLI 时读取。

## 1. 原生质检与局部修复闭环（P1–P4）

| 阶段 | 输入 | 动作 | 产出 | 中止条件 |
|---|---|---|---|---|
| **P1 读图** | `.eprj3` / `.epru` | `tools/epru_reader.py` 按 `(type, id)` 与递增 `ticket` 折叠 `.epcb2` 追加式日志、剔除 `null` 墓碑与非铜层图形线，校准 `mil` 与 `RULE` 单位陷阱 | `board.json` | 解析失败率 > 0 |
| **P2 评分** | `board.json` + `rules/lceda-rules.yaml` | `tools/route_score.py` 逐图元跑判据 + §5.1 走线代价函数（含 `RT-11B`、`RT-33`、`DFM-01/02/03`） | `audit.json` + 评审报告 | 命中致命项 |
| **P3 修复** | `audit.json` + DRC 报告 | `tools/drc_triage.py` + `tools/cli_bridge.py` 聚类批修可确定几何问题 | 修改后的 `.eprj3` 工程 | **连续 2 次修复后 DRC 未下降 → 熔断，回滚并出报告** |
| **P4 验收** | 修改后工程 + Gerber | `tools/cli_bridge.py --drc` 无头重铺铜、严格 DRC 与未连飞线 0 校验；重跑 P2 对比分数；`tools/gerber_gate.py --strict-dfm` 核验 Gerber 一致性与 CAM DFM（含圆弧 `G02/G03`、`RoundRect`、通孔 0 钢网、EP 分窗、过孔落入阻焊窗与丝印压阻焊） | `diff.json` + `gerber_gate_report.json` | 分数变差或不一致 → 回滚 |

Gerber 检查不一致时仍会写入 JSON 报告，控制台显示 `[FAIL]`，退出码为 `1`；一致时退出码为 `0`。缺少可选飞针文件不必然导致失败，此时不能声称已验证器件位号（`checks.components.identity_verified: false`）。

### 1.1 结果口径与物理受阻偏差

- 官方原生结果（原生 DRC、官方无头重铺铜/DRC）、冷重开回读与实时回读、保存文件解析、自写 `route_score.py` 分数分别记录其方法与值；自写脚本标为辅助观察，不称为官方签核或官方合格。计数或残余项冲突时并列保留，不挑有利口径。
- 硬门禁（官方 DRC/覆铜状态、Gerber 一致性门禁、规则要求全部清零的机检项）与评分观察项分开列；因锁定件、禁布区或实测几何间距确实无法消除的残余项写入 `deviations`：网络/对象、精确坐标、阻断物与间隙实测、为何不可改、复测条件。存在非零残余时，回执分列“已通过的硬门禁”和“残余项/偏差”，不得概括为“全套清零”。
- 编辑后保存并冷重开再读回；过孔/线段/铺铜的实时读数、保存解析与工作副本统计差异按实际来源分列，不强行归一。自写评分出现与官方 DRC 矛盾的计数（如悬空/盘中孔数超过对象总数）时先核查解析与统计范围，未证实的值不作为验收依据。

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
  4. **格式、墓碑与 PDF 魔数陷阱**：`open --path` 仅支持 `.eprj` / `.eprj2` / `.eprj3` / `.elib`（**不含 `.epro2`**）；`.epcb2`/`.esch2` 为追加式事务日志，删除对象写入 `HEADER||null|`，解析必须按 `(type, id)` 取最大 `ticket` 并过滤非铜层 `LINE`；调用 `extract_layout.py` 前须校验本地手册首字节为 `%PDF-`（防官网 WAF 拦截页伪装成 `.pdf`）；内部坐标与 `RULE` 数值实存 **mil**（`1 mil = 0.0254 mm`）。
  5. **会话清理**：无头 `invoke` 完成后务必执行 `session close --session <id> --destroy` 释放后台进程（不关闭用户手动打开的可见窗口）。

### 2.1 改板写后读回与布线顺序

- 任何写命令（如 `pcb.line.create` 等）返回 ok 后，先 `save` → `doc reload`（必要时 `doc open` + `doc reload`）→ 重新 dump/DRC 再判断；不信任同一事务内的 DRC/layout-lint 结果。CLI 命令串行执行；对象 ID 用回读的完整 `primitiveId`，不截前缀。
- 定位几何冲突同时检查有网与无网络焊盘（`net=""`）。布线顺序为：先信号（autoroute 可忽略 GND）→ 铺 GND → 逐一补连孤立 GND 焊盘；发现 GND 已铺铜后再拉线造成多处 Clearance 时，整网 rip-up 重排，不反复挪单个过孔。
- 疑似 autoroute 自交产生的微残差（如 0.23 mil Hole-to-Hole、dist=0 Track-to-Via）如实列为未清零项，不宣称 DRC passed。
