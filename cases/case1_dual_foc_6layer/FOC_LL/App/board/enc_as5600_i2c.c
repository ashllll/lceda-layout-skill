/**
 * @file enc_as5600_i2c.c
 * @brief 双路 AS5600 硬件 I2C1 / I2C3 采集（含断线退避与二阶 PLL 测速）。
 */
#include "enc_as5600_i2c.h"
#include "board_critical.h"
#include "i2c.h"
#include <math.h>
#include <string.h>

#define AS5600_DEV_ADDR          (0x36U << 1U)
#define AS5600_REG_STATUS        0x0BU
#define AS5600_RAD_PER_COUNT     (6.28318530718f / 32768.0f)
#define AS5600_POLL_STEP_US      400U    /* 交替轮询：单轴约 1.25 kHz */
#define AS5600_RETRY_OFFLINE_US  100000U /* 未接入/NACK 时 100 ms 重试一次，避免阻塞 USB 主循环 */
#define AS5600_TIMEOUT_US        4000U
#define AS5600_I2C_TIMEOUT_MS    2U

/* 适配 ~1.25 kHz 12-bit AS5600 的二阶过阻尼 PLL */
#define AS5600_PLL_P1_HZ         25.0f
#define AS5600_PLL_P2_HZ         90.0f
#define AS5600_PLL_KP            (6.28318530718f * (AS5600_PLL_P1_HZ + AS5600_PLL_P2_HZ))
#define AS5600_PLL_KI            (6.28318530718f * AS5600_PLL_P1_HZ * 6.28318530718f * AS5600_PLL_P2_HZ)

typedef struct
{
    EncoderSample sample;
    EncoderResult status;
    float theta_hat;
    uint32_t next_retry_us;
    bool have_previous;
    bool seen_position;
    bool speed_ref_valid;
    bool offline;
} As5600Ctx;

static As5600Ctx enc[MOTOR_AXIS_COUNT];
static uint8_t next_axis;
static uint32_t last_poll_us;
static bool initialized;

static I2C_HandleTypeDef *AxisI2c(unsigned int axis)
{
    return (axis == MOTOR_AXIS_M0) ? &hi2c1 : &hi2c3;
}

static float WrapPi(float angle)
{
    while (angle > 3.14159265359f)  { angle -= 6.28318530718f; }
    while (angle < -3.14159265359f) { angle += 6.28318530718f; }
    return angle;
}

void Encoder_Init(void)
{
    uint32_t saved = Board_EnterCritical();
    memset(enc, 0, sizeof(enc));
    for (unsigned int i = 0U; i < MOTOR_AXIS_COUNT; ++i)
    {
        enc[i].status = ENCODER_NOT_READY;
        enc[i].offline = false;
    }
    next_axis = 0U;
    last_poll_us = 0U;
    initialized = true;
    Board_ExitCritical(saved);
}

static void PollAxis(unsigned int axis, uint32_t now_us)
{
    I2C_HandleTypeDef *hi2c = AxisI2c(axis);
    uint8_t buf[3] = {0};
    HAL_StatusTypeDef st_hal = HAL_I2C_Mem_Read(hi2c, AS5600_DEV_ADDR, AS5600_REG_STATUS,
                                                I2C_MEMADD_SIZE_8BIT, buf, sizeof(buf),
                                                AS5600_I2C_TIMEOUT_MS);
    uint32_t sample_us = TIM5->CNT;

    As5600Ctx next;
    uint32_t saved = Board_EnterCritical();
    next = enc[axis];
    Board_ExitCritical(saved);

    if (st_hal != HAL_OK)
    {
        next.status = ENCODER_ERROR;
        next.offline = true;
        next.next_retry_us = now_us + AS5600_RETRY_OFFLINE_US;
        next.have_previous = false;
        next.sample.position_valid = false;
        next.sample.speed_valid = false;
        next.speed_ref_valid = false;
        /* 若总线偶发卡死则清标志保持可恢复 */
        __HAL_I2C_CLEAR_FLAG(hi2c, I2C_FLAG_AF | I2C_FLAG_BERR | I2C_FLAG_ARLO | I2C_FLAG_OVR);
    }
    else
    {
        next.offline = false;
        uint8_t mag = buf[0];
        uint16_t raw12 = (uint16_t)((((uint16_t)buf[1] & 0x0FU) << 8U) | buf[2]);
        uint16_t raw15 = (uint16_t)(raw12 << 3U);
        uint8_t st = 0U;
        if ((mag & 0x20U) == 0U) { st |= 0x04U; } /* MD=0 无磁铁 */
        if ((mag & 0x10U) != 0U) { st |= 0x02U; } /* ML=1 磁场过弱 */
        if ((mag & 0x08U) != 0U) { st |= 0x01U; } /* MH=1 磁场过强 */

        uint32_t dt_us = sample_us - next.sample.time_us;
        if ((st & 0x04U) != 0U)
        {
            next.have_previous = false;
            next.sample.position_valid = false;
        }
        else
        {
            if (next.have_previous && dt_us <= AS5600_TIMEOUT_US)
            {
                uint32_t delta = (uint32_t)raw15 - next.sample.angle_raw;
                next.sample.position_counts += (int16_t)(delta << 1U) >> 1U;
            }
            else
            {
                next.sample.position_counts = 0;
                next.sample.position_valid = !next.seen_position;
            }
            next.have_previous = true;
            next.seen_position = true;
        }

        float theta = (float)raw15 * AS5600_RAD_PER_COUNT;
        next.sample.speed_valid = next.speed_ref_valid && ((st & 0x04U) == 0U) &&
                                  dt_us > 0U && dt_us < AS5600_TIMEOUT_US;
        if (next.sample.speed_valid)
        {
            float dt = (float)dt_us * 1.0e-6f;
            float err = WrapPi(theta - next.theta_hat);
            next.sample.speed_rad_s += AS5600_PLL_KI * err * dt;
            next.theta_hat = WrapPi(next.theta_hat +
                                    (next.sample.speed_rad_s + AS5600_PLL_KP * err) * dt);
        }
        else
        {
            next.theta_hat = theta;
            next.sample.speed_rad_s = 0.0f;
        }
        next.sample.angle_raw = raw15;
        next.sample.angle_rad = theta;
        next.sample.status = st;
        next.sample.time_us = sample_us;
        next.speed_ref_valid = ((st & 0x04U) == 0U);
        next.status = (st != 0U) ? ENCODER_WARNING : ENCODER_OK;
    }

    saved = Board_EnterCritical();
    enc[axis] = next;
    Board_ExitCritical(saved);
}

void Encoder_Service(void)
{
    if (!initialized || (TIM5->CR1 & TIM_CR1_CEN) == 0U) { return; }
    uint32_t now_us = TIM5->CNT;
    if ((uint32_t)(now_us - last_poll_us) < AS5600_POLL_STEP_US) { return; }
    last_poll_us = now_us;

    unsigned int axis = next_axis;
    next_axis = (uint8_t)((axis + 1U) % MOTOR_AXIS_COUNT);

    if (enc[axis].offline && (int32_t)(now_us - enc[axis].next_retry_us) < 0)
    {
        return;
    }
    PollAxis(axis, now_us);
}

EncoderResult Encoder_ReadLatest(unsigned int axis, EncoderSample *sample)
{
    if (axis >= MOTOR_AXIS_COUNT || sample == NULL) { return ENCODER_ERROR; }
    uint32_t saved = Board_EnterCritical();
    EncoderResult res = initialized ? enc[axis].status : ENCODER_NOT_READY;
    if (res == ENCODER_OK || res == ENCODER_WARNING) { *sample = enc[axis].sample; }
    Board_ExitCritical(saved);
    return res;
}

bool Encoder_SetZero(unsigned int axis)
{
    if (axis >= MOTOR_AXIS_COUNT) { return false; }
    uint32_t saved = Board_EnterCritical();
    As5600Ctx *e = &enc[axis];
    /* 机械气隙受限时允许仅存在 ML(0x02) 弱磁告警，仍严格拦截 MD=0(0x04) 无磁铁与 MH=1(0x01) 强磁。 */
    bool mag_ok = (e->status == ENCODER_OK) ||
                  (e->status == ENCODER_WARNING && (e->sample.status & ~0x02U) == 0U);
    bool ok = mag_ok && e->have_previous &&
              (uint32_t)(TIM5->CNT - e->sample.time_us) <= AS5600_TIMEOUT_US;
    if (ok)
    {
        e->sample.position_counts = 0;
        e->sample.position_valid = true;
    }
    Board_ExitCritical(saved);
    return ok;
}

bool Encoder_IsOnline(unsigned int axis)
{
    return (axis < MOTOR_AXIS_COUNT) && !enc[axis].offline &&
           (enc[axis].status == ENCODER_OK || enc[axis].status == ENCODER_WARNING);
}
