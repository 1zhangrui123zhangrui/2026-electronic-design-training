#ifndef VOLTAGE_MONITOR_H
#define VOLTAGE_MONITOR_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f4xx_hal.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef enum { VOLTAGE_NORMAL = 0, VOLTAGE_WARNING, VOLTAGE_CRITICAL, VOLTAGE_OVERVOLTAGE, VOLTAGE_SENSOR_ERROR } Voltage_State;
typedef enum { VOLTAGE_OK = 0, VOLTAGE_ERROR_NULL, VOLTAGE_ERROR_PARAM, VOLTAGE_ERROR_HAL } Voltage_Status;

typedef struct {
    ADC_HandleTypeDef *adc;
    float vdda;
    float divider_top_ohm;
    float divider_bottom_ohm;
    float filter_alpha;
    float warning_voltage;
    float critical_voltage;
    float overvoltage;
    float hysteresis;
    uint32_t adc_timeout_ms;
} VoltageMonitor_Config;

typedef struct {
    VoltageMonitor_Config config;
    float voltage;
    uint16_t raw;
    Voltage_State state;
    bool filter_ready;
    bool initialized;
} VoltageMonitor_Handle;

Voltage_Status VoltageMonitor_Init(VoltageMonitor_Handle *handle, const VoltageMonitor_Config *config);
Voltage_Status VoltageMonitor_Sample(VoltageMonitor_Handle *handle);
Voltage_Status VoltageMonitor_UpdateRaw(VoltageMonitor_Handle *handle, uint16_t raw);
float VoltageMonitor_GetVoltage(const VoltageMonitor_Handle *handle);
Voltage_State VoltageMonitor_GetState(const VoltageMonitor_Handle *handle);
bool VoltageMonitor_DriveAllowed(const VoltageMonitor_Handle *handle);

#ifdef __cplusplus
}
#endif
#endif
