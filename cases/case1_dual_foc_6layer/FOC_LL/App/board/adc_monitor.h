/**
 * @file adc_monitor.h
 * @brief 母线电压（ADC1 注入组 PC2 = ADC1_IN8, R8=47K / R9=10K -> 5.7x 分压）低频监测。
 */
#ifndef ADC_MONITOR_H
#define ADC_MONITOR_H

#include <stdbool.h>
#include <stdint.h>

void AdcMonitor_Init(void);
void AdcMonitor_Stop(void);
void AdcMonitor_SetSyncMode(bool synced);
void AdcMonitor_TriggerFromIsr(void);
void AdcMonitor_Service(void);
bool AdcMonitor_ReadBusVoltage(float *voltage_v);

#endif
