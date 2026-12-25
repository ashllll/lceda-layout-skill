/**
 * @file motor_hw.h
 * @brief 双轴 DRV8313RHHR (3-PWM) + INA181A2 (0.03 Ω 双低侧采样) + AS5600 硬件抽象。
 */
#ifndef MOTOR_HW_H
#define MOTOR_HW_H

#include <stdbool.h>
#include <stdint.h>
#include "foc_board_config.h"

#define MOTOR_AXIS_M0        0  /* TIM1, ADC1 DMA HT, I2C1 (ENC0) */
#define MOTOR_AXIS_M1        1  /* TIM8, ADC1 DMA TC, I2C3 (ENC1) */
#define MOTOR_AXIS_COUNT     2
#define MOTOR_HW_DUTY_MARGIN FOC_DUTY_MARGIN

#define MOTOR_RAD_PER_COUNT  (6.2831853071795865f / 32768.0f)

#define MOTOR_FAULT_MEASUREMENT 0x01U /* 电流 ADC 错误 */
#define MOTOR_FAULT_STALE       0x02U /* 电流采样超时 */
#define MOTOR_FAULT_OVERCURRENT 0x04U /* 相电流过流 */
#define MOTOR_FAULT_BUS_VOLTAGE 0x08U /* 母线欠压/过压 */
#define MOTOR_FAULT_DRIVER      0x10U /* DRV8313 nFAULT 拉低 */
#define MOTOR_FAULT_OUTPUT      0x20U /* 预留 */
#define MOTOR_FAULT_BUS_SAMPLE  0x40U /* 母线采样无效 */
#define MOTOR_FAULT_ENCODER     0x80U /* AS5600 编码器错误或未接入 */

typedef struct
{
    int64_t position_counts;
    float ia_a;
    float ib_a;
    float mechanical_angle_rad;   /* [0, 2*pi) */
    float mechanical_speed_rad_s;
    float vbus_v;
    uint32_t current_time_us;
    uint32_t faults;
    float position_extrap_rad;
    bool position_valid;
    bool feedback_complete;
} MotorHwSample;

/** @brief 早期启动 TIM5、I2C1/I2C3 AS5600 与 ADC1/ADC2 采样（未焊 DRV8313 也可完整测逻辑与编码器）。 */
void MotorHw_EarlyBenchInit(void);
/** @brief 初始化并校准双轴电流零偏，拉高 DRV8313 nRESET，返回就绪轴掩码。 */
uint8_t MotorHw_Init(void);
uint8_t MotorHw_InitStage(void);
bool MotorHw_ReadSample(unsigned int axis, MotorHwSample *sample);
void MotorHw_WriteDuty(unsigned int axis, float duty_a, float duty_b, float duty_c);
bool MotorHw_SetOutputEnabled(unsigned int axis, bool enable);
bool MotorHw_ReadNFault(unsigned int axis);
bool MotorHw_ReadEnPin(unsigned int axis);
bool MotorHw_ReadNResetPin(unsigned int axis);
bool MotorHw_ReadKeyPressed(void);
void MotorHw_SetLed(unsigned int led_idx, bool on);

#endif
