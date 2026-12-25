/**
 * @file adc_monitor.c
 * @brief 软件触发 ADC1 注入组（PC2 = ADC1_IN8, R8=47K / R9=10K -> 5.7x 分压, 满量程 18.81V）。
 */
#include "adc_monitor.h"
#include "foc_board_config.h"
#include "board_critical.h"
#include "adc.h"

#define BUS_SAMPLE_PERIOD_MS  10U
#define BUS_SAMPLE_TIMEOUT_MS 50U
#define BUS_VOLTS_PER_COUNT   ((3.3f / 4096.0f) * FOC_VBUS_DIVIDER_RATIO)

static float bus_voltage_v;
static float bus_previous_v;
static float bus_filtered_v;
static uint32_t bus_time_ms;
static bool bus_valid;
static uint32_t started_ms;
static volatile bool sync_mode;

static void TriggerInjected(ADC_HandleTypeDef *hadc)
{
    ADC_TypeDef *inst = hadc->Instance;
    if ((inst->CR & ADC_CR_ADEN) == 0U)
    {
        (void)HAL_ADCEx_InjectedStart(hadc);
    }
    else if ((inst->CR & ADC_CR_JADSTART) == 0U)
    {
        SET_BIT(inst->CR, ADC_CR_JADSTART);
    }
}

void AdcMonitor_SetSyncMode(bool synced) { sync_mode = synced; }

void AdcMonitor_TriggerFromIsr(void)
{
    if ((ADC1->CR & (ADC_CR_ADEN | ADC_CR_JADSTART)) == ADC_CR_ADEN)
    {
        SET_BIT(ADC1->CR, ADC_CR_JADSTART);
    }
}

void AdcMonitor_Init(void)
{
    uint32_t saved = Board_EnterCritical();
    bus_valid = false;
    Board_ExitCritical(saved);
    started_ms = HAL_GetTick() - BUS_SAMPLE_PERIOD_MS;
    AdcMonitor_Service();
}

void AdcMonitor_Stop(void)
{
    sync_mode = false;
    uint32_t saved = Board_EnterCritical();
    bus_valid = false;
    Board_ExitCritical(saved);
    (void)HAL_ADCEx_InjectedStop(&hadc1);
}

void AdcMonitor_Service(void)
{
    uint32_t now = HAL_GetTick();
    if ((ADC1->ISR & ADC_ISR_JEOS) != 0U)
    {
        uint32_t saved = Board_EnterCritical();
        float v = (float)(ADC1->JDR1 & 0x0FFFU) * BUS_VOLTS_PER_COUNT;
        float lo = (bus_previous_v < bus_voltage_v) ? bus_previous_v : bus_voltage_v;
        float hi = (bus_previous_v > bus_voltage_v) ? bus_previous_v : bus_voltage_v;
        bus_filtered_v = bus_valid ? ((v < lo) ? lo : ((v > hi) ? hi : v)) : v;
        bus_previous_v = bus_valid ? bus_voltage_v : v;
        bus_voltage_v = v;
        bus_time_ms = now;
        bus_valid = true;
        ADC1->ISR = ADC_ISR_JEOS | ADC_ISR_JEOC;
        Board_ExitCritical(saved);
    }

    if (!sync_mode && (uint32_t)(now - started_ms) >= BUS_SAMPLE_PERIOD_MS)
    {
        started_ms = now;
        TriggerInjected(&hadc1);
    }
}

bool AdcMonitor_ReadBusVoltage(float *voltage_v)
{
    if (voltage_v == NULL) { return false; }
    uint32_t saved = Board_EnterCritical();
    bool valid = bus_valid;
    uint32_t time_ms = bus_time_ms;
    float filtered = bus_filtered_v;
    Board_ExitCritical(saved);
    if (!valid || (uint32_t)(HAL_GetTick() - time_ms) > BUS_SAMPLE_TIMEOUT_MS) { return false; }
    *voltage_v = filtered;
    return true;
}
