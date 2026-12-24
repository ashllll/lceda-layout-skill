/**
 * @file foc_board_config.h
 * @brief FOC_LL 实盘硬件参数（STM32G474RBT6 + 2xDRV8313RHHR + 4xINA181A2 + 2xAS5600）
 *        与东兴威 C2208 (120KV) 默认参数集中定义。
 *
 * 引脚来源：<FOC_LL>/pcb/PCB1.epcb2
 */
#ifndef FOC_BOARD_CONFIG_H
#define FOC_BOARD_CONFIG_H

/* ==================== 1. 电流采样链路（0.03 Ω 采样电阻 + INA181A2 50 V/V） ==================== */
#define FOC_SHUNT_OHM             0.030f  /* 实盘已更换为 0.03 Ω (R26/R27/R36/R37) */
#define FOC_INA_GAIN              50.0f   /* U9~U12: INA181A2 固定增益 50 V/V，REF=VREF_1V65 */
/*
 * INA181A2 引脚接法: IN+=M*_SHUNT_*(DRV8313 低侧源极), IN-=PGND, REF=1.65V。
 * 相电流流出电机经低侧管流向 PGND 时 IN+>IN-（输出>1.65V），此时定义为负相电流，故取 -1.0f。
 * 灵敏度 = 0.030 * 50 = 1.50 V/A，双向满量程 ±1.65/1.50 = ±1.10 A，
 * 12-bit 单次分辨率 0.537 mA/LSB（2 次采样和折算 0.269 mA/count）。
 */
#define FOC_CURRENT_SIGN          (-1.0f)
#define FOC_ADC_FULL_SCALE_A      (1.65f / (FOC_SHUNT_OHM * FOC_INA_GAIN)) /* 1.10 A */

/* 过流保护门限 = current_limit_a * 1.15 + 0.10 <= 1.078 A (< 1.10 A 满量程) */
#define FOC_CURRENT_TRIP_RATIO    1.15f
#define FOC_CURRENT_TRIP_MARGIN_A 0.10f
#define FOC_MAX_CONFIG_CURRENT_A  0.85f   /* C2208 额定 0.8A，12V 理论堵转 0.65A */

/* ==================== 2. 母线电压采样（PC2 = ADC1_IN8, R8=47K / R9=10K） ==================== */
#define FOC_VBUS_DIVIDER_RATIO    ((47.0f + 10.0f) / 10.0f) /* 5.7, 满量程 18.81 V */
#define FOC_BUS_MIN_V             8.0f
#define FOC_BUS_MAX_V             17.5f   /* 匹配 SMBJ18A 与 5.7x 分压满量程 (18.81V) */
#define FOC_BUS_RECOVER_MIN_V     8.5f
#define FOC_BUS_RECOVER_MAX_V     16.5f

/* ==================== 3. PWM 与控制环周期（适配 DRV8313RHHR 3-PWM） ==================== */
#define FOC_PWM_ARR               4250U   /* 170 MHz / (2 * 4250) = 20.000 kHz */
#define FOC_PWM_FREQ_HZ           20000.0f
#define FOC_DUTY_MARGIN           0.045f  /* 最小低侧导通窗 2.25 us (±1.125 us，仍宽于 1.18 us ADC 双采)，电压利用率 91% */
#define FOC_SPEED_DIVIDER         10U     /* 20 kHz / 10 = 2 kHz 速度/位置外环 */

/* ==================== 4. 东兴威 C2208 (120KV, 14N12P, 星形接法) ==================== */
#define MOTOR_DEFAULT_NAME          "C2208-120KV"
#define MOTOR_DEFAULT_POLE_PAIRS    7U
#define MOTOR_DEFAULT_R_PHASE_OHM   10.6f     /* 线电阻 21.2 Ω / 2 */
#define MOTOR_DEFAULT_LD_H          0.0053f   /* 5.3 mH */
#define MOTOR_DEFAULT_LQ_H          0.0053f   /* 5.3 mH */
#define MOTOR_DEFAULT_FLUX_WB       0.006563f /* Ke=0.0796/(sqrt(3)*7) */
#define MOTOR_DEFAULT_CURRENT_LIM_A 0.75f     /* 安全默认值（< 0.85A 上限） */
#define MOTOR_DEFAULT_SPEED_KP      0.015f    /* A/(rad/s) */
#define MOTOR_DEFAULT_SPEED_KI      0.15f     /* A/rad */

#define FOC_CURRENT_BW_HZ           400.0f
#define FOC_STAGE_RES_OHM           0.27f     /* DRV8313 Rds(on)≈0.24Ω + 0.03Ω 采样电阻 */
#define FOC_KP_MIN                  0.02f
#define FOC_KP_MAX                  60.0f
#define FOC_KI_MIN                  50.0f
#define FOC_KI_MAX                  150000.0f
#define FOC_SPEED_ACCEL_RPM         3000.0f

/* 零位标定参数（适配 10.6 Ω 相电阻 + 12V 母线） */
#define FOC_CAL_ZERO_CURRENT_A      0.40f
#define FOC_CAL_ZERO_MAX_VOLTAGE_V  5.5f
#define FOC_CAL_ZERO_VBUS_RATIO     0.48f
#define FOC_CAL_ZERO_CURRENT_KI     0.02f
#define FOC_CAL_CURRENT_LIMIT_A     0.95f

/* ==================== 5. 内部 Flash 配置存储（单 Bank 4 KB/页，末 3 页共 12 KB） ==================== */
#define FOC_FLASH_CFG_BASE          0x0801D000UL
#define FOC_FLASH_PAGE_BYTES        4096U
#define FOC_FLASH_M0_PAGE           29U
#define FOC_FLASH_M1_PAGE           30U
#define FOC_FLASH_CAN_PAGE          31U

/* ==================== 6. 固件标识 ==================== */
#define FOC_FW_VERSION              "2.0.0-FOC_LL"
#define FOC_HW_DESC                 "DRV8313+INA181A2+AS5600(I2C1/3)+InternalFlash"

#endif
