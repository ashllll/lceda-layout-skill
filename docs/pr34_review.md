# PR #34 维护者审查与安全加固

审查基线：`824c7b7`（main）；贡献者提交：`fdfd929`（Wyy3119，PR #34）。保留贡献者提交和功能，修复仅针对已有改动的边界风险。

| 模块 | 审查结果与处理 |
|---|---|
| `epru_reader.py` | 拒绝多个 PCB 候选，避免默默选错板；非法 UTF-8 不再静默替换。保留焊盘形状字段；弧、孔洞、多环等复杂铺铜标记为需复核。 |
| `route_score.py` / YAML | DFM-01 仍检测盘中孔候选；仅按用户显式提供的过孔 ID 和相同网络标记树脂塞孔例外。复杂 SW 铺铜不以近似面积判通过；RT-23 为并行走线候选，不能证明电气冗余。扩展后的评分模型带版本标记，拒绝与旧版直接比较。 |
| `auto_cleaner.py` | 默认为只读候选模式，不写工程；保留锁定走线。显式实验开关才写独立副本，目标文件不得存在，解析/评分检查完成才原子发布。不能凭评分或悬空端点数证明连通性。必须在嘉立创 EDA 中人工复核、重建铺铜并执行严格 DRC，再决定采用。 |
| `visual_report.py` | 样本和全量统计区分；空样本不表示通过；报告不得覆盖源工程或规则。 |
| `gerber_gate.py` | 按位号匹配时检查重复/缺失位号，保持 PAD* 额外条目提示。通过仅表示所检查的交付物一致性，不是 DRC 或量产认证。 |
| `cli_bridge.py` | 保留 PATH 优先逻辑，增加单测。 |
| 测试 | 保留原 25 项测试，新增 16 项边界回归。 |

## 使用说明

查看候选，不会生成输出工程：

```bash
python tools/auto_cleaner.py --input cases/case4_foc_board2/input/FOC_LL_Board2.zip --output work/candidate.zip --report work/candidates.json
```

仅在明确接受实验风险、能用原生软件复核时，才加 `--experimental-apply`。输出及报告必须使用新文件路径。不要将输出直接作为生产交付。

若实际制造工艺已确认，在生成的 `board.json` 中按过孔 ID 手工声明：
```json
{"fabrication": {"resin_plugged_via_ids": ["实际确认的过孔ID"]}}
```
保留其他字段；此声明只改变匹配网络的 DFM-01 盘中孔分类，不证明铜皮形状、短路或工艺可靠性，也不修改 PCB 工程。没有声明则保持原规则。

## 验证

```bash
python -m unittest discover -s tests -v
```

Board2 原始输入 133 器件、491 焊盘、432 过孔，27 处盘中孔候选与原基线一致；Gerber 板框、过孔数和组件位号核对通过。所有记录解析错误为 0。原有 Case 1/2 的原始输入未包含在仓库，只能使用已提交的历史产物和测试，不能声称现场重新跑过全部旧板。

Windows 本机复验：41/41 单元测试通过。原始整段 CLI 调用返回 REQUEST_TIMEOUT，不能视为通过；在全新 Board2 副本上分阶段调用，重建铺铜 29 区（repourOk=29），严格 DRC passed=true、detail=null，已关闭本次无头会话。补充修复 CLI 退出状态：调用超时、DRC 未通过、覆铜未确认均返回非零；回归测试覆盖失败与成功分支。此结果不证明实验自动清线后的实板性能或量产可靠性，自动清线仍保持只读默认。贡献者已[复核认可修订版](https://github.com/staystrongluo-eng/lceda-layout-skill/pull/34#issuecomment-7774980149)，并报告其自有 2 层与 4 层板复测未新增 DRC 错误；加固版已通过 PR #35 合并，合并后 CI 成功。
