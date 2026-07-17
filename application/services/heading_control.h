#ifndef HEADING_CONTROL_H
#define HEADING_CONTROL_H

#ifdef __cplusplus
extern "C" {
#endif

#include "pid_controller.h"
#include <stdbool.h>

typedef struct {
    PID_Config pid;
    float max_correction_mps;
    float max_wheel_speed_mps;
} HeadingControl_Config;

typedef struct {
    HeadingControl_Config config;
    PID_Handle pid;
    float target_yaw_deg;
    float yaw_error_deg;
    float correction_mps;
    bool active;
    bool initialized;
} HeadingControl_Handle;

bool HeadingControl_Init(HeadingControl_Handle *handle, const HeadingControl_Config *config);
void HeadingControl_Start(HeadingControl_Handle *handle, float current_yaw_deg);
void HeadingControl_Stop(HeadingControl_Handle *handle);
bool HeadingControl_Update(HeadingControl_Handle *handle, float base_speed_mps,
                           float current_yaw_deg, float dt_s,
                           float *left_target_mps, float *right_target_mps);

#ifdef __cplusplus
}
#endif
#endif
