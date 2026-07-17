#include "voltage_monitor.h"

static void Voltage_UpdateState(VoltageMonitor_Handle *h)
{
    float v = h->voltage;
    switch (h->state) {
    case VOLTAGE_CRITICAL:
        if (v >= h->config.critical_voltage + h->config.hysteresis) h->state = VOLTAGE_WARNING;
        break;
    case VOLTAGE_OVERVOLTAGE:
        if (v <= h->config.overvoltage - h->config.hysteresis) h->state = VOLTAGE_NORMAL;
        break;
    default:
        if (v >= h->config.overvoltage) h->state = VOLTAGE_OVERVOLTAGE;
        else if (v <= h->config.critical_voltage) h->state = VOLTAGE_CRITICAL;
        else if (v <= h->config.warning_voltage) h->state = VOLTAGE_WARNING;
        else if (v >= h->config.warning_voltage + h->config.hysteresis) h->state = VOLTAGE_NORMAL;
        break;
    }
}

Voltage_Status VoltageMonitor_Init(VoltageMonitor_Handle *h, const VoltageMonitor_Config *c)
{
    if (h == NULL || c == NULL) return VOLTAGE_ERROR_NULL;
    if (c->adc == NULL || c->adc->Instance == NULL || c->vdda <= 0.0f ||
        c->divider_top_ohm <= 0.0f || c->divider_bottom_ohm <= 0.0f ||
        c->filter_alpha <= 0.0f || c->filter_alpha > 1.0f ||
        c->critical_voltage <= 0.0f || c->warning_voltage <= c->critical_voltage ||
        c->overvoltage <= c->warning_voltage || c->hysteresis < 0.0f) return VOLTAGE_ERROR_PARAM;
    h->config = *c;
    h->voltage = 0.0f;
    h->raw = 0U;
    h->state = VOLTAGE_SENSOR_ERROR;
    h->filter_ready = false;
    h->initialized = true;
    return VOLTAGE_OK;
}

Voltage_Status VoltageMonitor_UpdateRaw(VoltageMonitor_Handle *h, uint16_t raw)
{
    float adc_voltage, input_voltage;
    if (h == NULL) return VOLTAGE_ERROR_NULL;
    if (!h->initialized || raw > 4095U) return VOLTAGE_ERROR_PARAM;
    h->raw = raw;
    adc_voltage = (float)raw * h->config.vdda / 4095.0f;
    input_voltage = adc_voltage * (h->config.divider_top_ohm + h->config.divider_bottom_ohm) /
                    h->config.divider_bottom_ohm;
    if (!h->filter_ready) {
        h->voltage = input_voltage;
        h->filter_ready = true;
        h->state = VOLTAGE_NORMAL;
    } else {
        h->voltage += h->config.filter_alpha * (input_voltage - h->voltage);
    }
    Voltage_UpdateState(h);
    return VOLTAGE_OK;
}

Voltage_Status VoltageMonitor_Sample(VoltageMonitor_Handle *h)
{
    uint16_t raw;
    if (h == NULL) return VOLTAGE_ERROR_NULL;
    if (!h->initialized) return VOLTAGE_ERROR_PARAM;
    if (HAL_ADC_Start(h->config.adc) != HAL_OK) return VOLTAGE_ERROR_HAL;
    if (HAL_ADC_PollForConversion(h->config.adc, h->config.adc_timeout_ms) != HAL_OK) {
        (void)HAL_ADC_Stop(h->config.adc);
        h->state = VOLTAGE_SENSOR_ERROR;
        return VOLTAGE_ERROR_HAL;
    }
    raw = (uint16_t)HAL_ADC_GetValue(h->config.adc);
    (void)HAL_ADC_Stop(h->config.adc);
    return VoltageMonitor_UpdateRaw(h, raw);
}

float VoltageMonitor_GetVoltage(const VoltageMonitor_Handle *h)
{
    return (h != NULL && h->initialized) ? h->voltage : 0.0f;
}

Voltage_State VoltageMonitor_GetState(const VoltageMonitor_Handle *h)
{
    return (h != NULL && h->initialized) ? h->state : VOLTAGE_SENSOR_ERROR;
}

bool VoltageMonitor_DriveAllowed(const VoltageMonitor_Handle *h)
{
    Voltage_State state = VoltageMonitor_GetState(h);
    return state == VOLTAGE_NORMAL || state == VOLTAGE_WARNING;
}
