/**
 * @file adc_current.h
 * @brief 2 路 ADC 同步采样双轴两相电流（ADC1=IA, ADC2=IB, TIM1_TRGO2 40 kHz, HT=M0 / TC=M1）。
 */
#ifndef ADC_CURRENT_H
#define ADC_CURRENT_H

#include "motor_hw.h"

#define ADC_CURRENT_TIMEOUT_US 200U

typedef struct
{
    uint16_t sum[2];         /* A/B 两相各连采 2 次之和 (0..8190) */
    uint32_t sample_time_us; /* 采样中点时刻 (TIM5, us) */
    uint32_t completed_us;   /* DMA 完成时刻 (TIM5, us) */
    uint32_t faults;
} AdcCurrentAxisFrame;

void AdcCurrent_CalibrateHardware(void);
bool AdcCurrent_StartDma(void);
void AdcCurrent_Stop(void);
uint8_t AdcCurrent_CalibrateOffsets(uint8_t axis_mask, float offset[MOTOR_AXIS_COUNT][2]);
void AdcCurrent_ClearFaults(void);
bool AdcCurrent_ReadAxis(unsigned int axis, AdcCurrentAxisFrame *frame);
bool AdcCurrent_IsAlive(void);

/* 由 app.c 实现的单轴 20 kHz 快环回调 */
void AdcCurrent_OnAxisSample(unsigned int axis);

#endif
