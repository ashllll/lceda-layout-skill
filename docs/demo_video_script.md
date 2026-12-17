# 全流程演示视频与分镜时间轴

> 发布话题/简介：`#AI画PCB选嘉立创EDA` `#嘉立创EDA AI生态热身赛`
> - **抖音在线观看**：https://v.douyin.com/pRbpCSID_9Q/
> - **GitHub 在线查看（1080p · 2 分 08 秒 · 含人声讲解）**：https://github.com/staystrongluo-eng/lceda-layout-skill/blob/media/FOC_LL_Demo_v11_16x9.mp4
> - **直接下载 MP4（22.0 MB）**：https://github.com/staystrongluo-eng/lceda-layout-skill/raw/media/FOC_LL_Demo_v11_16x9.mp4
> - **高清封面原图（16:9 & 3:4）**：https://github.com/staystrongluo-eng/lceda-layout-skill/tree/media

## 成片精确时间轴（128.00s · 30fps · 1920×1080）

| 时间段 | 对应章节 | 画面与实测证据 |
|---|---|---|
| `00:00 – 00:06` | 亮点导览 | 首帧三段斜向渐变封面淡入 → 6 层 `FOC_LL` 满铜 1,352 走线与双 2208 无刷电机整机预览 |
| `00:06 – 00:22` | Skill 挂载与官方 CLI 接入 | Antigravity 切换极高思考、一句话挂载开源 Skill、查立创库待确认清单、本机终端 5ms 握手 `lceda-pro` V4.1.128 CLI |
| `00:22 – 00:35` | 5 页规范原理图自动绘制 | 按 `skills/lceda-sch-rules` 规范分模块绘制 `PWR` / `MCU` / `COMM_ENC` / `DRV_M0` / `DRV_M1` 5 页原理图，官方 CLI 电气校验 0 错误 |
| `00:35 – 00:48` | MATLAB / Simulink 闭环仿真 | 20kHz 三环 FOC 仿真：电流环上升 0.25 ms、7 段式 SVPWM 马鞍波、AS5600 角度外推使 d 轴抖动收敛 13 倍 |
| `00:48 – 00:53` | 6 层板框与磁力布局 | 嘉立创 EDA 拉出 `62×42 mm` 六层板框，133 个器件按功率/驱动/主控/接口分区自动排布 |
| `00:53 – 01:04` | 双 AI 接力与 5 条布线铁律 | 交棒 Codex 拉满「极高」思考，下达 5 条工程布线铁律：横平竖直、禁穿阻容、禁分叉、过孔预检、DRC 归零 |
| `01:04 – 01:24` | 6 层满铜布线、量化自检与官方 DRC | 1,352 条走线连续生长、开尔文采样与散热过孔阵、6 层 29 块铺铜瀑布流满；`route_score.py` 违例清零、2 次熔断自愈、`cli_bridge.py --drc` 官方严格 DRC 0 错误通过 |
| `01:24 – 01:38` | 3D 物理仿真与参数化外壳 | 2D 满铜直出真实 3D 实板，多层 PI 压降 / 76.2°C 热场 / EMC 近场仿真（6 层参考地屏蔽抑制 -16.78 dB）；Fusion 360 参数化生成透明免支撑外壳实测 0 干涉 |
| `01:38 – 01:45` | Blender 光追装配与上电起转 | 光追合盖锁紧 M3 螺丝、双 2208 电机相线/编码器插合、插入 XT30 12V 电源与 USB Type-C、双电机顺滑起转 |
| `01:45 – 01:56` | FOC-LL Studio 上位机实时联调 | 实感双电机音效 + 上位机键入 `500 → 1000 RPM` 闭环跟踪、`15 mN·m` 负载抗扰与 `-500 RPM` 反转，`Id` 恒定零解耦 |
| `01:56 – 02:08` | 开源复现与下期预告 | 展示开源仓库、`lceda-pro` 官方 CLI 闭环与 `npx skills add staystrongluo-eng/lceda-layout-skill` 一键安装，预告下期实板上电测试 |

## 复现核心命令（对应视频演示闭环）

```bash
# 1. 一键安装本 Skill（含 PCB + 原理图双规范）
npx skills add staystrongluo-eng/lceda-layout-skill

# 2. 官方 CLI 环境自检与无头覆铜 + 严格 DRC
python tools/cli_bridge.py --doctor
python tools/cli_bridge.py --drc <工程路径>.eprj3 --output cli_drc.json

# 3. 原理图规范体检 + PCB 几何与美学量化评分 + 熔断聚类 + Gerber 一致性闸门
python skills/lceda-sch-rules/scripts/check_sch_rules.py <Schematic目录或.esch2>
python tools/epru_reader.py --input <工程路径> --output board.json
python tools/route_score.py --board board.json --rules rules/lceda-rules.yaml --output audit.json
python tools/drc_triage.py --violations <drc.json> --history 4,4,4 --output triage_report.json
python tools/gerber_gate.py --board board.json --gerber <gerber.zip> --output gerber_gate_report.json
```

## 验收完成状态

- 对照 [`ACCEPTANCE.md`](../ACCEPTANCE.md)：**A1–A8 全部 8/8 通过（100%）**；41/41 自动化单元测试通过（GitHub Actions CI 持续验证）。
- 当前限制：自动清线与 AI 布线结果不替代最终工艺复核，打样前仍建议人工核对回流地孔距离、盘中孔工艺及大电流载流温升。
