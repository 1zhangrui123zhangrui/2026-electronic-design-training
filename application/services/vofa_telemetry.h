#ifndef VOFA_TELEMETRY_H
#define VOFA_TELEMETRY_H

#ifdef __cplusplus
extern "C" {
#endif

#include "hc05.h"
#include <stdbool.h>
#include <stdint.h>

typedef enum { VOFA_PROTOCOL_FIREWATER = 0, VOFA_PROTOCOL_JUSTFLOAT } VOFA_Protocol;

typedef struct {
    float target_speed_mps;
    float car_speed_mps;
    float left_speed_mps;
    float right_speed_mps;
    float target_yaw_deg;
    float current_yaw_deg;
    float battery_voltage;
    float left_duty_percent;
    float right_duty_percent;
    float car_state;
} VOFA_Frame;

typedef struct {
    HC05_Handle *transport;
    VOFA_Protocol protocol;
    uint32_t timeout_ms;
    uint32_t sent_frames;
    uint32_t failed_frames;
    bool initialized;
} VOFA_Handle;

bool VOFA_Init(VOFA_Handle *handle, HC05_Handle *transport,
               VOFA_Protocol protocol, uint32_t timeout_ms);
bool VOFA_SendFrame(VOFA_Handle *handle, const VOFA_Frame *frame);

#ifdef __cplusplus
}
#endif
#endif
