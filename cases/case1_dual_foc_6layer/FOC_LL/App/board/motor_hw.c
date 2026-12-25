/**
 * @file motor_hw.c
 * @brief TIM1/TIM8 180° 错相 20 kHz 3-PWM 输出、DRV8313 EN/nRESET/nFAULT 控制与双电阻电流重构。
 */
#include "motor_hw.h"
#include "enc_as5600_i2c.h"
#include "foc.h"
#include "board_critical.h"
#include "adc_current.h"
#include "adc_monitor.h"
#include "tim.h"
#include "main.h"
#include <math.h>

#define MOTOR_ADC_V_PER_COUNT    (3.3f / 4096.0f)
#define MOTOR_TWO_PI             6.2831853071795865f
#define MOTOR_ENCODER_TIMEOUT_US 4000U

static float current_offset[MOTOR_AXIS_COUNT][2];
static float current_scale;
static uint8_t ready_mask;
static uint8_t init_stage;
static bool duty_preloaded[MOTOR_AXIS_COUNT];
static bool timers_started;

uint8_t MotorHw_InitStage(void) { return init_stage; }

static TIM_HandleTypeDef *AxisTimer(unsigned int axis)
{
    return (axis == MOTOR_AXIS_M0) ? &htim1 : &htim8;
}

static void SetEnGate(unsigned int axis, GPIO_PinState level)
{
    if (axis == MOTOR_AXIS_M0) { HAL_GPIO_WritePin(M0_EN_GPIO_Port, M0_EN_Pin, level); }
    else                       { HAL_GPIO_WritePin(M1_EN_GPIO_Port, M1_EN_Pin, level); }
}

static void SetNReset(unsigned int axis, GPIO_PinState level)
{
    if (axis == MOTOR_AXIS_M0) { HAL_GPIO_WritePin(M0_NRESET_GPIO_Port, M0_NRESET_Pin, level); }
    else                       { HAL_GPIO_WritePin(M1_NRESET_GPIO_Port, M1_NRESET_Pin, level); }
}

bool MotorHw_ReadNFault(unsigned int axis)
{
    /* 低电平有效：返回 true 表示触发 nFAULT 故障 */
    GPIO_PinState s = (axis == MOTOR_AXIS_M0)
                          ? HAL_GPIO_ReadPin(M0_NFAULT_GPIO_Port, M0_NFAULT_Pin)
                          : HAL_GPIO_ReadPin(M1_NFAULT_GPIO_Port, M1_NFAULT_Pin);
    return (s == GPIO_PIN_RESET);
}

bool MotorHw_ReadEnPin(unsigned int axis)
{
    GPIO_PinState s = (axis == MOTOR_AXIS_M0)
                          ? HAL_GPIO_ReadPin(M0_EN_GPIO_Port, M0_EN_Pin)
                          : HAL_GPIO_ReadPin(M1_EN_GPIO_Port, M1_EN_Pin);
    return (s == GPIO_PIN_SET);
}

bool MotorHw_ReadNResetPin(unsigned int axis)
{
    GPIO_PinState s = (axis == MOTOR_AXIS_M0)
                          ? HAL_GPIO_ReadPin(M0_NRESET_GPIO_Port, M0_NRESET_Pin)
                          : HAL_GPIO_ReadPin(M1_NRESET_GPIO_Port, M1_NRESET_Pin);
    return (s == GPIO_PIN_SET);
}

bool MotorHw_ReadKeyPressed(void)
{
    return HAL_GPIO_ReadPin(KEY_1_GPIO_Port, KEY_1_Pin) == GPIO_PIN_RESET;
}

void MotorHw_SetLed(unsigned int led_idx, bool on)
{
    /* PCB1: LED2(蓝, PB0) 和 LED3(红, PB1) 均高电平点亮 */
    if (led_idx == 0U)
    {
        HAL_GPIO_WritePin(LED_1_GPIO_Port, LED_1_Pin, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
    }
    else
    {
        HAL_GPIO_WritePin(LED_2_GPIO_Port, LED_2_Pin, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
    }
}

static float Clamp01(float v)
{
    if (v < 0.0f) { return 0.0f; }
    if (v > 1.0f) { return 1.0f; }
    return v;
}

void MotorHw_WriteDuty(unsigned int axis, float duty_a, float duty_b, float duty_c)
{
    TIM_HandleTypeDef *htim = AxisTimer(axis);
    TIM_TypeDef *t = htim->Instance;
    float arr = (float)t->ARR;
    uint32_t ccr_a = (uint32_t)(Clamp01(duty_a) * arr + 0.5f);
    uint32_t ccr_b = (uint32_t)(Clamp01(duty_b) * arr + 0.5f);
    uint32_t ccr_c = (uint32_t)(Clamp01(duty_c) * arr + 0.5f);

    uint32_t saved = Board_EnterCritical();
    t->CCR1 = ccr_a;
    t->CCR2 = ccr_b;
    t->CCR3 = ccr_c;
    duty_preloaded[axis] = true;
    Board_ExitCritical(saved);
}

bool MotorHw_SetOutputEnabled(unsigned int axis, bool enable)
{
    TIM_HandleTypeDef *htim = AxisTimer(axis);
    bool ok = false;
    uint32_t saved = Board_EnterCritical();
    if (!enable)
    {
        SetEnGate(axis, GPIO_PIN_RESET);
        __HAL_TIM_MOE_DISABLE_UNCONDITIONALLY(htim);
        duty_preloaded[axis] = false;
        ok = true;
    }
    else if ((ready_mask & (1U << axis)) != 0U && duty_preloaded[axis] &&
             (htim->Instance->CR1 & TIM_CR1_CEN) != 0U &&
             !MotorHw_ReadNFault(axis))
    {
        __HAL_TIM_MOE_ENABLE(htim);
        SetEnGate(axis, GPIO_PIN_SET);
        ok = (htim->Instance->BDTR & TIM_BDTR_MOE) != 0U;
    }
    Board_ExitCritical(saved);
    return ok;
}

static void StartStaggeredTimers(void)
{
    if (timers_started) { return; }

    for (unsigned int i = 0U; i < MOTOR_AXIS_COUNT; ++i)
    {
        SetEnGate(i, GPIO_PIN_RESET);
        SetNReset(i, GPIO_PIN_RESET);
        TIM_TypeDef *t = AxisTimer(i)->Instance;
        CLEAR_BIT(t->CR1, TIM_CR1_CEN);
        t->CNT = 0U;
        t->RCR = 0U;
        CLEAR_BIT(t->BDTR, TIM_BDTR_MOE | TIM_BDTR_AOE);
        SET_BIT(t->BDTR, TIM_BDTR_OSSI);
        /* DRV8313 仅使用 3 路高侧 PWM (CH1/2/3)，无互补输出；显式配置为 PWM Mode 1 + 预装载 */
        MODIFY_REG(t->CCMR1,
                   TIM_CCMR1_OC1M | TIM_CCMR1_OC1PE | TIM_CCMR1_CC1S |
                   TIM_CCMR1_OC2M | TIM_CCMR1_OC2PE | TIM_CCMR1_CC2S,
                   (TIM_OCMODE_PWM1) | TIM_CCMR1_OC1PE |
                   (TIM_OCMODE_PWM1 << 8U) | TIM_CCMR1_OC2PE);
        MODIFY_REG(t->CCMR2,
                   TIM_CCMR2_OC3M | TIM_CCMR2_OC3PE | TIM_CCMR2_CC3S,
                   (TIM_OCMODE_PWM1) | TIM_CCMR2_OC3PE);
        SET_BIT(t->CCER, TIM_CCER_CC1E | TIM_CCER_CC2E | TIM_CCER_CC3E);
        MotorHw_WriteDuty(i, 0.5f, 0.5f, 0.5f);
        t->EGR = TIM_EGR_UG;
        t->SR = 0U;
    }

    /* TIM1/TIM8 180° 错相启动（MOE 和 DRV8313 EN 均保持关闭，绝对安全） */
    TIM1->CNT = 0U;
    CLEAR_BIT(TIM1->CR1, TIM_CR1_DIR);
    MODIFY_REG(TIM8->CR1, TIM_CR1_CMS, TIM_COUNTERMODE_CENTERALIGNED1);
    uint32_t tim8_cms = TIM8->CR1 & TIM_CR1_CMS;
    CLEAR_BIT(TIM8->CR1, TIM_CR1_CMS);
    SET_BIT(TIM8->CR1, TIM_CR1_DIR);
    SET_BIT(TIM8->CR1, tim8_cms);
    TIM8->CNT = TIM8->ARR;
    TIM1->SR = 0U;
    TIM8->SR = 0U;

    MODIFY_REG(TIM1->CR2, TIM_CR2_MMS, TIM_TRGO_ENABLE);
    MODIFY_REG(TIM8->SMCR, TIM_SMCR_SMS | TIM_SMCR_TS, TIM_SLAVEMODE_TRIGGER | TIM_TS_ITR0);
    SET_BIT(TIM1->CR1, TIM_CR1_CEN);
    MODIFY_REG(TIM1->CR2, TIM_CR2_MMS, TIM_TRGO_UPDATE);
    timers_started = true;
}

void MotorHw_EarlyBenchInit(void)
{
    /* 0.03 Ω * 50 V/V = 1.50 V/A; 2 次采样之和需乘 0.5 */
    current_scale = FOC_CURRENT_SIGN * (0.5f * MOTOR_ADC_V_PER_COUNT) /
                    (FOC_SHUNT_OHM * FOC_INA_GAIN);
    current_offset[0][0] = current_offset[0][1] = 4096.0f;
    current_offset[1][0] = current_offset[1][1] = 4096.0f;
    ready_mask = 0U;
    init_stage = 1U;

    Encoder_Init();
    StartStaggeredTimers();
    (void)AdcCurrent_StartDma();
    /* 保持 DRV8313 处于复位关闭态，等母线就绪再唤醒，未焊驱动芯片时 USB/AS5600/VBUS 均可正常测试 */
}

uint8_t MotorHw_Init(void)
{
    ready_mask = 0U;
    init_stage = 1U;
    StartStaggeredTimers();
    if (!timers_started) { init_stage = 3U; return 0U; }

    /* 拉高 DRV8313 nRESET，保持 EN=LOW（功率级 Hi-Z），留足启动稳定时间 */
    SetEnGate(MOTOR_AXIS_M0, GPIO_PIN_RESET);
    SetEnGate(MOTOR_AXIS_M1, GPIO_PIN_RESET);
    SetNReset(MOTOR_AXIS_M0, GPIO_PIN_SET);
    SetNReset(MOTOR_AXIS_M1, GPIO_PIN_SET);
    HAL_Delay(5U);

    uint8_t detected = 0U;
    for (unsigned int i = 0U; i < MOTOR_AXIS_COUNT; ++i)
    {
        if (!MotorHw_ReadNFault(i))
        {
            detected |= (uint8_t)(1U << i);
        }
    }
    if (detected == 0U)
    {
        init_stage = 2U;
        return 0U;
    }

    detected = AdcCurrent_CalibrateOffsets(detected, current_offset);
    if (detected == 0U)
    {
        init_stage = 4U;
        return 0U;
    }

    duty_preloaded[0] = duty_preloaded[1] = false;
    ready_mask = detected;
    init_stage = 0U;
    return ready_mask;
}

bool MotorHw_ReadSample(unsigned int axis, MotorHwSample *sample)
{
    if (axis >= MOTOR_AXIS_COUNT || sample == NULL) { return false; }
    *sample = (MotorHwSample){0};

    AdcCurrentAxisFrame af;
    bool have_adc = AdcCurrent_ReadAxis(axis, &af);
    if (have_adc)
    {
        sample->ia_a = ((float)af.sum[0] - current_offset[axis][0]) * current_scale;
        sample->ib_a = ((float)af.sum[1] - current_offset[axis][1]) * current_scale;
        sample->current_time_us = af.sample_time_us;
        sample->faults = af.faults;
    }
    else
    {
        sample->faults |= MOTOR_FAULT_MEASUREMENT;
    }

    if (MotorHw_ReadNFault(axis)) { sample->faults |= MOTOR_FAULT_DRIVER; }

    bool bus_ok = AdcMonitor_ReadBusVoltage(&sample->vbus_v);
    if (!bus_ok) { sample->faults |= MOTOR_FAULT_BUS_SAMPLE; }

    EncoderSample enc;
    EncoderResult er = Encoder_ReadLatest(axis, &enc);
    if ((er == ENCODER_OK || er == ENCODER_WARNING) &&
        (uint32_t)(TIM5->CNT - enc.time_us) < MOTOR_ENCODER_TIMEOUT_US)
    {
        int32_t dt_us = have_adc ? (int32_t)(sample->current_time_us - enc.time_us) : 0;
        float extrap = enc.speed_rad_s * (float)dt_us * 1.0e-6f;
        int direction = Foc_GetConfig(axis)->encoder_direction;
        sample->position_counts = (direction < 0) ? -enc.position_counts : enc.position_counts;
        sample->position_extrap_rad = extrap * (float)direction;
        sample->position_valid = enc.position_valid;

        float ang = enc.angle_rad + extrap;
        if (ang >= MOTOR_TWO_PI)      { ang -= MOTOR_TWO_PI * (float)(int32_t)(ang * (1.0f / MOTOR_TWO_PI)); }
        else if (ang < 0.0f)          { ang -= MOTOR_TWO_PI * (float)((int32_t)(ang * (1.0f / MOTOR_TWO_PI)) - 1); }
        if (ang < 0.0f)               { ang += MOTOR_TWO_PI; }
        sample->mechanical_angle_rad = (ang >= MOTOR_TWO_PI) ? 0.0f : ang;
        sample->mechanical_speed_rad_s = enc.speed_rad_s;
        sample->feedback_complete = bus_ok && enc.speed_valid;
    }
    else
    {
        sample->faults |= MOTOR_FAULT_ENCODER;
    }

    return true;
}
