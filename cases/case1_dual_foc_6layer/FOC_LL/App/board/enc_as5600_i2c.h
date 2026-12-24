/**
 * @file enc_as5600_i2c.h
 * @brief 双路 AS5600 硬件 I2C 驱动（ENC0=I2C1 PA15/PB7，ENC1=I2C3 PC8/PC9）。
 */
#ifndef ENC_AS5600_I2C_H
#define ENC_AS5600_I2C_H

#include <stdbool.h>
#include <stdint.h>
#include "motor_hw.h"

typedef enum
{
    ENCODER_OK = 0,
    ENCODER_NOT_READY,
    ENCODER_BUSY,
    ENCODER_ERROR,
    ENCODER_WARNING
} EncoderResult;

typedef struct
{
    int64_t position_counts;
    uint16_t angle_raw; /* 0..32767 (AS5600 12-bit << 3) */
    float angle_rad;    /* [0, 2*pi) */
    uint8_t status;     /* bit0:MH强磁, bit1:ML弱磁, bit2:MD未检测到磁铁 */
    uint32_t time_us;   /* 采样时刻 (TIM5) */
    float speed_rad_s;  /* 二阶 PLL 机械角速度 */
    bool position_valid;
    bool speed_valid;
} EncoderSample;

void Encoder_Init(void);
void Encoder_Service(void);
EncoderResult Encoder_ReadLatest(unsigned int axis, EncoderSample *sample);
bool Encoder_SetZero(unsigned int axis);
bool Encoder_IsOnline(unsigned int axis);

#endif
