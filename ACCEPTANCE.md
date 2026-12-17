# 目标验收表（ACCEPTANCE）

> 说明：本表用于逐项对照立项目标与仓库内可复现证据。状态仅允许填写：`待验` / `通过` / `未达`。当前进度：**7/8 通过（87.5%）**。

| 编号 | 目标 | 证据路径 | 判定方法 | 状态 |
|---|---|---|---|---|
| A1 | 原生工程（`.eprj3` / `.epru`）无失真解析为板级图模型，且正确处理 `mil` 与 `RULE` 单位陷阱 | `tools/epru_reader.py`、`cases/case1_dual_foc_6layer/expected/board.json` | 解析记录失败率 = 0（27,029 条 0 错误）；板框、线宽、过孔与 `RULE` 阈值换算一致 | 通过 |
| A2 | 工程规范编译为机器可读判据，完成逐图元违规定位与 §5.1 七项走线代价评分 | `rules/lceda-rules.yaml`、`tools/route_score.py`、`cases/case1_dual_foc_6layer/expected/audit.json`、`cases/case2_buck_mcu_4layer/expected/audit.json` | 对 Case 1（6 层 FOC）与 Case 2（4 层平衡小车）输出 `audit.json` 与分项代价报告，无漏报与假阳性 | 通过 |
| A3 | 通过嘉立创EDA CLI 实质接入 `.eprj3` 工程并执行事务化局部几何修复 | `tools/cli_bridge.py`、`tools/drc_triage.py`、`benchmarks/logs/cli_case1_drc.json`、`benchmarks/logs/cli_case2_drc.json`、`cases/case3_conflict_recovery/expected/triage_breaker_report.json` | 本机 `lceda-pro 4.1.128` 实测 Case 1（6194 ms）与 Case 2（6 块覆铜重建 + 14979 ms）无头严格 DRC 均通过（`passed: true`）；Case 3 连续 2 次 DRC 未降触发熔断并回滚 | 通过 |
| A4 | 器件官方 PDF 手册 Layout Guidelines 提取与可测判据映射 | `tools/extract_layout.py`、`cases/case2_buck_mcu_4layer/expected/msy8089_layout_criteria.json`、`cases/case1_dual_foc_6layer/expected/tps54302_layout_criteria.json`、`cases/case1_dual_foc_6layer/expected/drv8313_layout_criteria.json` | 实测提取 MSY8089AAAC（6 条，P.8）与 TI TPS54302（10 条，P.21-22），无独立布局章的 TI DRV8313 正确触发 `blocked` 防编造保护；含文档编号、版本与页码 | 通过 |
| A5 | 交付物闸门：Gerber 与原生工程一致性校验 | `tools/gerber_gate.py`、`cases/case1_dual_foc_6layer/expected/gerber_gate_report.json` | 板框 62.0×42.0 mm、364 个 0.3048 mm 过孔与 133 元件全部一致通过 | 通过 |
| A6 | 3 个可运行测试案例端到端验收（含真实 6 层 FOC_LL、4 层平衡小车与异常熔断用例） | [Case 1](cases/case1_dual_foc_6layer/)、[Case 2](cases/case2_buck_mcu_4layer/)、[Case 3](cases/case3_conflict_recovery/)、[Case 4](cases/case4_foc_board2/) | Case 1、2 仅保留历史实测产物，公开仓库没有原始输入，无法独立重跑；Case 3 可复现样例熔断逻辑，Case 4 提供完整 Board2 工程、Gerber 与复核命令，但不替代原定的 4 层案例 | 未达 |
| A7 | 至少 1 家以上大模型厂商可复现运行记录（多厂商同案例验证加分） | `benchmarks/model_matrix.md`、`benchmarks/logs/cli_case1_drc.json`、`benchmarks/logs/cli_case2_drc.json` | 已记录 Gemini 4 Neon 超高（Google Antigravity）在 Case 1 与 CLI 工具链在 Case 2 的完整运行指标与本机官方 CLI 日志 | 通过 |
| A8 | 仓库规范与演示视频交付 | `README.md`、`docs/demo_video_script.md`、`docs/images/demo_video_cover_16x9.jpg`、`media` 分支 `FOC_LL_Demo_v11_16x9.mp4`、[抖音演示视频](https://v.douyin.com/pRbpCSID_9Q/) | 含连续真实 Commit/PR、中文 README、完整复现说明及 `#嘉立创EDA AI生态热身赛` 全流程演示视频 | 通过 |
