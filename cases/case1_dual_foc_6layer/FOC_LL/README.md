# FOC_LL 双轴无刷 FOC 固件与上位机（v2.0.0-FOC_LL）

本目录为 `FOC_LL v1.0`（Board1）实板验证通过的完整固件源码、Companion PC 上位机与实测实验数据，详见 **[TEST_REPORT.md](TEST_REPORT.md)**。

> **说明**：为保持 `lceda-layout-skill` 仓库 `main` 分支秒级轻量（`npx skills add`），本目录不包含可通过 CubeMX 自动生成的 STM32CubeG4 官方 `Drivers/` 库（约 72.7 MB）和 Keil 编译产物。使用 STM32CubeMX 打开 `FOC_LL.ioc` 点击 **GENERATE CODE** 即可一键生成 `Drivers/`。

## 实测硬件配置
- **主控**：`STM32G474RBT6`（`170 MHz`，单 Bank 4 KB 页，末 3 页 `0x0801D000..0x0801FFFF` 共 12 KB 存储参数与齿槽补偿表）
- **驱动**：`2 × DRV8313RHHR`（`3-PWM 20 kHz`，`FOC_DUTY_MARGIN = 0.045` → 91% 电压利用率）
- **电流采样**：`4 × INA181A2`（`G = 50 V/V`）+ 实盘更换为 **`0.03 Ω`** 采样电阻（`1.50 V/A`，满量程 `±1.10 A`，配置上限 `0.85 A`）
- **编码器**：`2 × AS5600`（`I2C1: PA15/PB7`，`I2C3: PC8/PC9`）
- **适配电机**：东兴威 `C2208`（`120 KV`, `7 PP`, 星形接法，相电阻 `Rs = 10.6 Ω`, `Ld = Lq = 5.3 mH`, `ψf = 0.006563 Wb`）
- **通信**：WinUSB Bulk（`0xCAFE:0x40A4`，内置 MS OS 2.0 描述符）— `Host 50 Hz` / `Config` / `VOFA+ 1 kHz`

## 目录结构

| 路径 | 内容 |
| --- | --- |
| `App/` | 双轴 FOC 控制器（`20 kHz` 电流环 / `2 kHz` 速度与位置外环 / CORDIC / SVPWM）、齿槽前馈、自动标定、Flash 参数存储、WinUSB/CAN 命令与板载 `follow` 电子轴 |
| `Core/` | STM32CubeMX 生成的外设初始化（ADC/TIM/I2C/FDCAN/USB/CORDIC） |
| `MDK-ARM/` | Keil 工程文件（`FOC_LL.uvprojx`）、启动文件与链接脚本（`stm32g474xx_flash.sct`，已限制 `ER_IROM1` 至 `0x0001D000`） |
| `FOC_LL.ioc` | STM32CubeMX 工程配置（用于重新生成 `Drivers/`） |
| `HostTool/` | **FOC_LL Studio** PyQt5 上位机（遵循 `dickwu/apple-design-skill` 规范，自动跟随系统浅/深色）及随动/电子弹簧演示脚本 |
| `TEST_REPORT.md` | 全部实机闭环实验数据汇总报告（电流环 / 堵转 / 过流保护 / 齿槽 A/B / 极限转速 / 60 s 耐久 / 位置环 / 板载 2 kHz 随动） |

## 常用 USB 文本命令
- 基础与诊断：`info`、`diag <0|1>`、`param show <0|1>`、`joint show <0|1>`、`can show`
- 闭环控制：`enable <0|1> <0|1>`、`stop <0|1>`、`zero <0|1>`、`iq <axis> <A>`、`id <axis> <A>`、`speed <axis> <RPM>`、`position <axis> <rad>`
- **板载 2 kHz 零延迟电子轴**（不经 PC）：
  - `follow <master> <slave> [ratio=1] [kp=20] [max_vel=80] [ff=0.85]`
  - `follow show` / `follow off`

## 编译与烧录注意事项
1. 用 Keil MDK-ARM 打开 `MDK-ARM/FOC_LL.uvprojx` 编译（`0 Error(s), 0 Warning(s)`）。
2. **`STM32G474RBT6` 为单 Bank 4 KB 页**，使用 `pyocd` 烧录时**必须禁用 `smart_flash`** 且**严禁使用 `--chip-erase`**（以免擦除 `0x0801D000` 标定参数）：
   ```bash
   pyocd load -t stm32g474rbtx -O smart_flash=false -e sector MDK-ARM/FOC_LL/FOC_LL.hex
   ```

## 运行上位机
```bash
cd HostTool
pip install -r requirements.txt
python foc_host_gui.py          # 自动跟随系统浅色/深色
python foc_host_gui.py --demo   # 无硬件离线演示
```

## 已知硬件提醒
- `U6` 封装按 `TCAN3414DR`（Pin 5 = `SHDN` 接地）设计；若实贴为 `TCAN3413DR`（Pin 5 = `VIO`），使用 `FDCAN2` 前需将 Pin 5 翘起飞线至 `3V3` 或更换芯片。
- 母线采样分压 `5.7×`（满量程 `18.81 V`），板载 `SMBJ18A`，过压保护阈值 `17.5 V`（建议 3S / 4S 供电，勿接 5S/6S）。
