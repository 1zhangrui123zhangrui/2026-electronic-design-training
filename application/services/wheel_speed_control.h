#ifndef WHEEL_SPEED_CONTROL_H
#define WHEEL_SPEED_CONTROL_H

#ifdef __cplusplus
extern "C" {
#endif

#include "pid_controller.h"
#include "tb6612.h"

#include <stdbool.h>
#include <stdint.h>

#define WHEEL_SPEED_CONTROL_WHEEL_COUNT 2U

typedef enum
{
    WHEEL_SPEED_LEFT = 0,
    WHEEL_SPEED_RIGHT = 1
} WheelSpeedControl_WheelId;

typedef enum
{
    WHEEL_MOTION_STOPPED = 0,
    WHEEL_MOTION_TRACKING,
    WHEEL_MOTION_RAMP_TO_ZERO,
    WHEEL_MOTION_WAIT_STOP,
    WHEEL_MOTION_FAULT
} WheelSpeedControl_MotionState;

typedef enum
{
    WHEEL_FAULT_NONE = 0U,
    WHEEL_FAULT_SUPPLY = (1UL << 0),
    WHEEL_FAULT_OVER_TEMPERATURE = (1UL << 1),
    WHEEL_FAULT_OVER_CURRENT = (1UL << 2),
    WHEEL_FAULT_LEFT_STALL = (1UL << 3),
    WHEEL_FAULT_RIGHT_STALL = (1UL << 4),
    WHEEL_FAULT_DRIVER = (1UL << 5)
} WheelSpeedControl_Fault;

typedef struct
{
    PID_Config pid;
    float feedforward_duty_per_mps;
    float minimum_effective_duty;
    float max_duty;
    float ramp_up_percent_per_cycle;
    float ramp_down_percent_per_cycle;
    float stop_speed_threshold_mps;
    float stall_duty_threshold;
    float stall_speed_threshold_mps;
    float stall_timeout_s;
} WheelSpeedControl_WheelConfig;

typedef struct
{
    TB6612_HandleTypeDef *driver;
    WheelSpeedControl_WheelConfig wheel[WHEEL_SPEED_CONTROL_WHEEL_COUNT];
    float target_zero_threshold_mps;
    float reverse_stable_time_s;
} WheelSpeedControl_Config;

typedef struct
{
    WheelSpeedControl_Config config;
    PID_Handle pid[WHEEL_SPEED_CONTROL_WHEEL_COUNT];
    float requested_duty[WHEEL_SPEED_CONTROL_WHEEL_COUNT];
    float applied_duty[WHEEL_SPEED_CONTROL_WHEEL_COUNT];
    float stop_stable_elapsed_s[WHEEL_SPEED_CONTROL_WHEEL_COUNT];
    float stall_elapsed_s[WHEEL_SPEED_CONTROL_WHEEL_COUNT];
    WheelSpeedControl_MotionState motion_state[WHEEL_SPEED_CONTROL_WHEEL_COUNT];
    uint32_t fault_flags;
    bool supply_ok;
    bool temperature_ok;
    bool current_ok;
    bool enabled;
    bool initialized;
} WheelSpeedControl_Handle;

bool WheelSpeedControl_Init(WheelSpeedControl_Handle *handle,
                            const WheelSpeedControl_Config *config);
bool WheelSpeedControl_Enable(WheelSpeedControl_Handle *handle);
void WheelSpeedControl_Disable(WheelSpeedControl_Handle *handle, bool brake);
void WheelSpeedControl_Reset(WheelSpeedControl_Handle *handle);

void WheelSpeedControl_SetSafetyInputs(WheelSpeedControl_Handle *handle,
                                       bool supply_ok,
                                       bool temperature_ok,
                                       bool current_ok);
bool WheelSpeedControl_ClearFaults(WheelSpeedControl_Handle *handle);
uint32_t WheelSpeedControl_GetFaults(const WheelSpeedControl_Handle *handle);
WheelSpeedControl_MotionState WheelSpeedControl_GetMotionState(
    const WheelSpeedControl_Handle *handle,
    WheelSpeedControl_WheelId wheel);
float WheelSpeedControl_GetAppliedDuty(const WheelSpeedControl_Handle *handle,
                                       WheelSpeedControl_WheelId wheel);

bool WheelSpeedControl_Update(WheelSpeedControl_Handle *handle,
                              float left_target_mps,
                              float right_target_mps,
                              float left_measured_mps,
                              float right_measured_mps,
                              float dt_s);

#ifdef __cplusplus
}
#endif
#endif
