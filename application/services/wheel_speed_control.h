#ifndef WHEEL_SPEED_CONTROL_H
#define WHEEL_SPEED_CONTROL_H

#ifdef __cplusplus
extern "C" {
#endif

#include "pid_controller.h"
#include "tb6612.h"
#include <stdbool.h>

typedef struct {
    TB6612_HandleTypeDef *driver;
    PID_Config left_pid;
    PID_Config right_pid;
    float feedforward_duty_per_mps;
    float minimum_effective_duty;
    float stop_speed_threshold_mps;
    float max_duty;
} WheelSpeedControl_Config;

typedef struct {
    WheelSpeedControl_Config config;
    PID_Handle left_pid;
    PID_Handle right_pid;
    float left_output_duty;
    float right_output_duty;
    bool enabled;
    bool initialized;
} WheelSpeedControl_Handle;

bool WheelSpeedControl_Init(WheelSpeedControl_Handle *handle, const WheelSpeedControl_Config *config);
bool WheelSpeedControl_Enable(WheelSpeedControl_Handle *handle);
void WheelSpeedControl_Disable(WheelSpeedControl_Handle *handle, bool brake);
void WheelSpeedControl_Reset(WheelSpeedControl_Handle *handle);
bool WheelSpeedControl_Update(WheelSpeedControl_Handle *handle,
                              float left_target_mps, float right_target_mps,
                              float left_measured_mps, float right_measured_mps,
                              float dt_s);

#ifdef __cplusplus
}
#endif
#endif
