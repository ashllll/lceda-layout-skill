/**
 * @file adc_current.c
 * @brief 双路 ADC (ADC1/ADC2) 同步 DMA 采集双轴两相低侧电流（INA181A2 + 0.03 Ω）。
 *
 * - ADC1 (DMA1_Ch2): Rank1..2 = PA0 (IN1, M0_IA), Rank3..4 = PC0 (IN6, M1_IA)
 * - ADC2 (DMA1_Ch1): Rank1..2 = PA1 (IN2, M0_IB), Rank3..4 = PC1 (IN7, M1_IB)
 * - TIM1_TRGO2 在中心对齐谷底/峰顶触发（40 kHz），ADC1 DMA HT→M0 (20 kHz), TC→M1 (20 kHz)。
 */
#include "adc_current.h"
#include "adc_monitor.h"
#include "app.h"
#include "board_critical.h"
#include "adc.h"
#include "tim.h"
#include <string.h>

#define ZERO_SAMPLES         256U
#define ZERO_TIMEOUT_MS      50U
#define ZERO_MIN_SUM         3072.0f /* 理论中点 4096 (VREF_1V65)，允许 ±25% */
#define ZERO_MAX_SUM         5120.0f
#define MONITOR_TRIGGER_DIV  400U    /* 40 kHz / 400 = 100 Hz 触发 VBUS 注入采样 */

extern DMA_HandleTypeDef hdma_adc2;

static uint16_t adc1_buf[4]; /* [0..1]=M0_IA, [2..3]=M1_IA */
static uint16_t adc2_buf[4]; /* [0..1]=M0_IB, [2..3]=M1_IB */

static AdcCurrentAxisFrame latest[MOTOR_AXIS_COUNT];
static volatile bool running;
static volatile bool have_frame[MOTOR_AXIS_COUNT];
static volatile uint32_t adc_faults;
static uint16_t monitor_div_cnt;

static volatile bool cal_active;
static uint32_t cal_sums[MOTOR_AXIS_COUNT][2];
static volatile uint32_t cal_counts[MOTOR_AXIS_COUNT];

void AdcCurrent_CalibrateHardware(void)
{
    (void)HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED);
    (void)HAL_ADCEx_Calibration_Start(&hadc2, ADC_SINGLE_ENDED);
}

void AdcCurrent_Stop(void)
{
    running = false;
    cal_active = false;
    AdcMonitor_SetSyncMode(false);
    (void)HAL_ADC_Stop_DMA(&hadc1);
    (void)HAL_ADC_Stop_DMA(&hadc2);
}

bool AdcCurrent_StartDma(void)
{
    AdcCurrent_Stop();
    adc_faults = 0U;
    monitor_div_cnt = MONITOR_TRIGGER_DIV - 1U;
    have_frame[0] = false;
    have_frame[1] = false;
    memset(latest, 0, sizeof(latest));

    /* 启动 TIM5 1 MHz 单调微秒时基 */
    TIM5->EGR = TIM_EGR_UG;
    TIM5->CNT = 0U;
    SET_BIT(TIM5->CR1, TIM_CR1_CEN);

    /* 先启 ADC2 DMA 并关闭其中断，再启 ADC1 DMA（仅保留 HT/TC） */
    if (HAL_ADC_Start_DMA(&hadc2, (uint32_t *)adc2_buf, 4U) != HAL_OK)
    {
        AdcCurrent_Stop();
        return false;
    }
    __HAL_DMA_DISABLE_IT(&hdma_adc2, DMA_IT_TC | DMA_IT_HT | DMA_IT_TE);
    DMA1->IFCR = DMA_IFCR_CGIF1;

    if (HAL_ADC_Start_DMA(&hadc1, (uint32_t *)adc1_buf, 4U) != HAL_OK)
    {
        AdcCurrent_Stop();
        return false;
    }
    AdcMonitor_SetSyncMode(true);
    return true;
}

uint8_t AdcCurrent_CalibrateOffsets(uint8_t axis_mask, float offset[MOTOR_AXIS_COUNT][2])
{
    uint8_t calibrated = axis_mask;
    for (unsigned int i = 0U; i < MOTOR_AXIS_COUNT; ++i)
    {
        offset[i][0] = 4096.0f;
        offset[i][1] = 4096.0f;
    }
    if (axis_mask == 0U) { return 0U; }

    HAL_Delay(2U);

    uint32_t saved = Board_EnterCritical();
    memset(cal_sums, 0, sizeof(cal_sums));
    cal_counts[0] = 0U;
    cal_counts[1] = 0U;
    adc_faults = 0U;
    cal_active = true;
    Board_ExitCritical(saved);

    uint32_t t0 = HAL_GetTick();
    while ((uint32_t)(HAL_GetTick() - t0) < ZERO_TIMEOUT_MS)
    {
        bool done = true;
        for (unsigned int i = 0U; i < MOTOR_AXIS_COUNT; ++i)
        {
            if ((calibrated & (1U << i)) != 0U && cal_counts[i] < ZERO_SAMPLES)
            {
                done = false;
            }
        }
        if (done) { break; }
    }
    cal_active = false;
    if (adc_faults != 0U) { return 0U; }

    for (unsigned int i = 0U; i < MOTOR_AXIS_COUNT; ++i)
    {
        if ((calibrated & (1U << i)) == 0U) { continue; }
        if (cal_counts[i] < ZERO_SAMPLES)
        {
            calibrated &= (uint8_t)~(1U << i);
            continue;
        }
        for (unsigned int p = 0U; p < 2U; ++p)
        {
            offset[i][p] = (float)cal_sums[i][p] / (float)ZERO_SAMPLES;
            if (offset[i][p] < ZERO_MIN_SUM || offset[i][p] > ZERO_MAX_SUM)
            {
                calibrated &= (uint8_t)~(1U << i);
            }
        }
    }
    if (calibrated == 0U) { return 0U; }
    HAL_Delay(1U);
    running = true;
    return calibrated;
}

static void HandleAxisSample(unsigned int axis)
{
    uint32_t now = TIM5->CNT;
    AdcCurrentAxisFrame *f = &latest[axis];

    uint32_t ready_mask = (axis == MOTOR_AXIS_M0) ? DMA_ISR_HTIF1 : DMA_ISR_TCIF1;
    uint32_t clear_mask = (axis == MOTOR_AXIS_M0) ? DMA_IFCR_CHTIF1 : DMA_IFCR_CTCIF1;

    uint32_t guard = 512U;
    while ((DMA1->ISR & ready_mask) != ready_mask && guard-- > 0U)
    {
    }
    bool ready = (DMA1->ISR & ready_mask) == ready_mask;
    DMA1->IFCR = clear_mask;
    if (!ready)
    {
        adc_faults |= MOTOR_FAULT_MEASUREMENT;
        if (!cal_active && running) { AdcCurrent_OnAxisSample(axis); }
        return;
    }
    __DMB();
    if (axis == MOTOR_AXIS_M0)
    {
        f->sum[0] = (uint16_t)(adc1_buf[0] + adc1_buf[1]);
        f->sum[1] = (uint16_t)(adc2_buf[0] + adc2_buf[1]);
    }
    else
    {
        f->sum[0] = (uint16_t)(adc1_buf[2] + adc1_buf[3]);
        f->sum[1] = (uint16_t)(adc2_buf[2] + adc2_buf[3]);
    }
    f->completed_us = now;
    f->sample_time_us = now - 1U;
    have_frame[axis] = true;

    if (++monitor_div_cnt >= MONITOR_TRIGGER_DIV)
    {
        monitor_div_cnt = 0U;
        AdcMonitor_TriggerFromIsr();
    }

    if (cal_active)
    {
        if (cal_counts[axis] < ZERO_SAMPLES)
        {
            cal_sums[axis][0] += f->sum[0];
            cal_sums[axis][1] += f->sum[1];
            ++cal_counts[axis];
        }
    }
    else if (running)
    {
        AdcCurrent_OnAxisSample(axis);
    }
}

void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc == &hadc1) { HandleAxisSample(MOTOR_AXIS_M0); }
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc == &hadc1) { HandleAxisSample(MOTOR_AXIS_M1); }
}

void HAL_ADC_ErrorCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc == &hadc1 || hadc == &hadc2)
    {
        adc_faults |= MOTOR_FAULT_MEASUREMENT;
    }
}

void AdcCurrent_ClearFaults(void)
{
    uint32_t saved = Board_EnterCritical();
    adc_faults = 0U;
    Board_ExitCritical(saved);
}

bool AdcCurrent_ReadAxis(unsigned int axis, AdcCurrentAxisFrame *frame)
{
    if (axis >= MOTOR_AXIS_COUNT || frame == NULL) { return false; }
    uint32_t saved = Board_EnterCritical();
    if (!have_frame[axis])
    {
        Board_ExitCritical(saved);
        return false;
    }
    *frame = latest[axis];
    frame->faults = adc_faults;
    Board_ExitCritical(saved);

    if ((int32_t)(TIM5->CNT - frame->completed_us) > (int32_t)ADC_CURRENT_TIMEOUT_US)
    {
        frame->faults |= MOTOR_FAULT_STALE;
    }
    return true;
}

bool AdcCurrent_IsAlive(void)
{
    uint32_t saved = Board_EnterCritical();
    bool valid = have_frame[0] && have_frame[1];
    uint32_t ts0 = latest[0].completed_us;
    uint32_t ts1 = latest[1].completed_us;
    Board_ExitCritical(saved);

    uint32_t now = TIM5->CNT;
    return valid &&
           (int32_t)(now - ts0) <= (int32_t)ADC_CURRENT_TIMEOUT_US &&
           (int32_t)(now - ts1) <= (int32_t)ADC_CURRENT_TIMEOUT_US;
}
