#ifndef PID_CONTROLLER_H
#define PID_CONTROLLER_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>

typedef struct {
    float kp;
    float ki;
    float kd;
    float output_min;
    float output_max;
    float integrator_min;
    float integrator_max;
    float derivative_filter_tau;
    bool derivative_on_measurement;
} PID_Config;

typedef struct {
    PID_Config config;
    float integrator;
    float previous_error;
    float previous_measurement;
    float derivative;
    float output;
    bool first_update;
    bool initialized;
} PID_Handle;

bool PID_Init(PID_Handle *handle, const PID_Config *config);
void PID_Reset(PID_Handle *handle);
bool PID_SetTunings(PID_Handle *handle, float kp, float ki, float kd);
float PID_Update(PID_Handle *handle, float setpoint, float measurement, float dt_s);
float PID_UpdateError(PID_Handle *handle, float error, float dt_s);
float PID_GetOutput(const PID_Handle *handle);

#ifdef __cplusplus
}
#endif
#endif
