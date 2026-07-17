#include "wheel_speed_control.h"

static float Wheel_Abs(float value)
{
    return (value < 0.0f) ? -value : value;
}

static float Wheel_Clamp(float value, float low, float high)
{
    if (value < low)
    {
        return low;
    }
    if (value > high)
    {
        return high;
    }
    return value;
}

static int8_t Wheel_Sign(float value)
{
    if (value > 0.0f)
    {
        return 1;
    }
    if (value < 0.0f)
    {
        return -1;
    }
    return 0;
}

static int16_t Wheel_ToInteger(float value)
{
    return (int16_t)((value >= 0.0f) ? (value + 0.5f) : (value - 0.5f));
}

static bool Wheel_IsValidId(WheelSpeedControl_WheelId wheel)
{
    return ((wheel == WHEEL_SPEED_LEFT) || (wheel == WHEEL_SPEED_RIGHT));
}

static bool Wheel_IsValidConfig(const WheelSpeedControl_Config *config)
{
    uint32_t i;

    if ((config == NULL) || (config->driver == NULL) ||
        !config->driver->initialized ||
        (config->target_zero_threshold_mps < 0.0f) ||
        (config->reverse_stable_time_s <= 0.0f))
    {
        return false;
    }

    for (i = 0U; i < WHEEL_SPEED_CONTROL_WHEEL_COUNT; ++i)
    {
        const WheelSpeedControl_WheelConfig *wheel = &config->wheel[i];

        if ((wheel->feedforward_duty_per_mps < 0.0f) ||
            (wheel->minimum_effective_duty < 0.0f) ||
            (wheel->max_duty <= 0.0f) || (wheel->max_duty > 100.0f) ||
            (wheel->minimum_effective_duty > wheel->max_duty) ||
            (wheel->ramp_up_percent_per_cycle <= 0.0f) ||
            (wheel->ramp_up_percent_per_cycle > 5.0f) ||
            (wheel->ramp_down_percent_per_cycle <= 0.0f) ||
            (wheel->ramp_down_percent_per_cycle > 5.0f) ||
            (wheel->stop_speed_threshold_mps < 0.0f) ||
            (wheel->stall_duty_threshold <= 0.0f) ||
            (wheel->stall_duty_threshold > wheel->max_duty) ||
            (wheel->stall_speed_threshold_mps < 0.0f) ||
            (wheel->stall_timeout_s <= 0.0f))
        {
            return false;
        }
    }

    return true;
}

static void Wheel_ClearRuntime(WheelSpeedControl_Handle *handle)
{
    uint32_t i;

    for (i = 0U; i < WHEEL_SPEED_CONTROL_WHEEL_COUNT; ++i)
    {
        PID_Reset(&handle->pid[i]);
        handle->requested_duty[i] = 0.0f;
        handle->applied_duty[i] = 0.0f;
        handle->stop_stable_elapsed_s[i] = 0.0f;
        handle->stall_elapsed_s[i] = 0.0f;
        handle->motion_state[i] = WHEEL_MOTION_STOPPED;
    }
}

static void Wheel_LatchFault(WheelSpeedControl_Handle *handle,
                             uint32_t fault_flags)
{
    uint32_t i;

    if ((handle == NULL) || !handle->initialized ||
        (fault_flags == WHEEL_FAULT_NONE))
    {
        return;
    }

    handle->fault_flags |= fault_flags;
    handle->enabled = false;
    for (i = 0U; i < WHEEL_SPEED_CONTROL_WHEEL_COUNT; ++i)
    {
        PID_Reset(&handle->pid[i]);
        handle->requested_duty[i] = 0.0f;
        handle->applied_duty[i] = 0.0f;
        handle->motion_state[i] = WHEEL_MOTION_FAULT;
    }
    (void)TB6612_StopAll(handle->config.driver, TB6612_STOP_COAST);
    (void)TB6612_EnterStandby(handle->config.driver);
}

static float Wheel_Approach(float current,
                            float target,
                            const WheelSpeedControl_WheelConfig *config)
{
    float step = (Wheel_Abs(target) > Wheel_Abs(current))
                     ? config->ramp_up_percent_per_cycle
                     : config->ramp_down_percent_per_cycle;
    float difference = target - current;

    if (difference > step)
    {
        difference = step;
    }
    else if (difference < -step)
    {
        difference = -step;
    }
    return current + difference;
}

static float Wheel_CalculateRequestedDuty(WheelSpeedControl_Handle *handle,
                                           uint32_t wheel_id,
                                           float target_mps,
                                           float measured_mps,
                                           float dt_s)
{
    WheelSpeedControl_WheelConfig *config = &handle->config.wheel[wheel_id];
    PID_Handle *pid = &handle->pid[wheel_id];
    float feedforward;
    float feedback;
    float output;

    if (Wheel_Abs(target_mps) <= handle->config.target_zero_threshold_mps)
    {
        PID_Reset(pid);
        return 0.0f;
    }

    feedforward = config->feedforward_duty_per_mps * target_mps;
    feedforward += (target_mps > 0.0f) ? config->minimum_effective_duty
                                       : -config->minimum_effective_duty;
    feedforward = Wheel_Clamp(feedforward,
                              -config->max_duty,
                              config->max_duty);

    if (target_mps > 0.0f)
    {
        pid->config.output_min = -feedforward;
        pid->config.output_max = config->max_duty - feedforward;
    }
    else
    {
        pid->config.output_min = -config->max_duty - feedforward;
        pid->config.output_max = -feedforward;
    }

    feedback = PID_Update(pid, target_mps, measured_mps, dt_s);
    output = Wheel_Clamp(feedforward + feedback,
                         -config->max_duty,
                         config->max_duty);

    if (((target_mps > 0.0f) && (output < 0.0f)) ||
        ((target_mps < 0.0f) && (output > 0.0f)))
    {
        output = 0.0f;
    }
    return output;
}

static void Wheel_UpdateMotionState(WheelSpeedControl_Handle *handle,
                                    uint32_t wheel_id,
                                    float measured_mps,
                                    float dt_s)
{
    const WheelSpeedControl_WheelConfig *config =
        &handle->config.wheel[wheel_id];
    float requested = handle->requested_duty[wheel_id];
    float applied = handle->applied_duty[wheel_id];
    int8_t requested_sign = Wheel_Sign(requested);
    int8_t applied_sign = Wheel_Sign(applied);

    switch (handle->motion_state[wheel_id])
    {
    case WHEEL_MOTION_STOPPED:
        applied = 0.0f;
        if (requested_sign != 0)
        {
            handle->motion_state[wheel_id] = WHEEL_MOTION_TRACKING;
            applied = Wheel_Approach(applied, requested, config);
        }
        break;

    case WHEEL_MOTION_TRACKING:
        if ((applied_sign != 0) && (requested_sign != 0) &&
            (applied_sign != requested_sign))
        {
            PID_Reset(&handle->pid[wheel_id]);
            handle->motion_state[wheel_id] = WHEEL_MOTION_RAMP_TO_ZERO;
            handle->stop_stable_elapsed_s[wheel_id] = 0.0f;
            applied = Wheel_Approach(applied, 0.0f, config);
        }
        else
        {
            applied = Wheel_Approach(applied, requested, config);
            if ((requested_sign == 0) && (applied == 0.0f))
            {
                handle->motion_state[wheel_id] = WHEEL_MOTION_WAIT_STOP;
                handle->stop_stable_elapsed_s[wheel_id] = 0.0f;
            }
        }
        break;

    case WHEEL_MOTION_RAMP_TO_ZERO:
        if ((applied_sign != 0) && (requested_sign == applied_sign))
        {
            handle->motion_state[wheel_id] = WHEEL_MOTION_TRACKING;
            applied = Wheel_Approach(applied, requested, config);
        }
        else
        {
            applied = Wheel_Approach(applied, 0.0f, config);
            if (applied == 0.0f)
            {
                handle->motion_state[wheel_id] = WHEEL_MOTION_WAIT_STOP;
                handle->stop_stable_elapsed_s[wheel_id] = 0.0f;
            }
        }
        break;

    case WHEEL_MOTION_WAIT_STOP:
        applied = 0.0f;
        if (Wheel_Abs(measured_mps) <= config->stop_speed_threshold_mps)
        {
            handle->stop_stable_elapsed_s[wheel_id] += dt_s;
        }
        else
        {
            handle->stop_stable_elapsed_s[wheel_id] = 0.0f;
        }

        if (handle->stop_stable_elapsed_s[wheel_id] >=
            handle->config.reverse_stable_time_s)
        {
            PID_Reset(&handle->pid[wheel_id]);
            handle->stop_stable_elapsed_s[wheel_id] = 0.0f;
            if (requested_sign == 0)
            {
                handle->motion_state[wheel_id] = WHEEL_MOTION_STOPPED;
            }
            else
            {
                handle->motion_state[wheel_id] = WHEEL_MOTION_TRACKING;
                applied = Wheel_Approach(0.0f, requested, config);
            }
        }
        break;

    case WHEEL_MOTION_FAULT:
    default:
        applied = 0.0f;
        break;
    }

    handle->applied_duty[wheel_id] = applied;
}

static uint32_t Wheel_UpdateStallDetection(WheelSpeedControl_Handle *handle,
                                           uint32_t wheel_id,
                                           float target_mps,
                                           float measured_mps,
                                           float dt_s)
{
    const WheelSpeedControl_WheelConfig *config =
        &handle->config.wheel[wheel_id];

    if ((handle->motion_state[wheel_id] == WHEEL_MOTION_TRACKING) &&
        (Wheel_Abs(target_mps) > handle->config.target_zero_threshold_mps) &&
        (Wheel_Abs(handle->applied_duty[wheel_id]) >=
         config->stall_duty_threshold) &&
        (Wheel_Abs(measured_mps) <= config->stall_speed_threshold_mps))
    {
        handle->stall_elapsed_s[wheel_id] += dt_s;
    }
    else
    {
        handle->stall_elapsed_s[wheel_id] = 0.0f;
    }

    if (handle->stall_elapsed_s[wheel_id] >= config->stall_timeout_s)
    {
        return (wheel_id == WHEEL_SPEED_LEFT) ? WHEEL_FAULT_LEFT_STALL
                                               : WHEEL_FAULT_RIGHT_STALL;
    }
    return WHEEL_FAULT_NONE;
}

bool WheelSpeedControl_Init(WheelSpeedControl_Handle *handle,
                            const WheelSpeedControl_Config *config)
{
    uint32_t i;

    if ((handle == NULL) || !Wheel_IsValidConfig(config))
    {
        return false;
    }

    handle->config = *config;
    handle->initialized = false;
    for (i = 0U; i < WHEEL_SPEED_CONTROL_WHEEL_COUNT; ++i)
    {
        if (!PID_Init(&handle->pid[i], &config->wheel[i].pid))
        {
            return false;
        }
    }

    handle->fault_flags = WHEEL_FAULT_NONE;
    handle->supply_ok = true;
    handle->temperature_ok = true;
    handle->current_ok = true;
    handle->enabled = false;
    handle->initialized = true;
    Wheel_ClearRuntime(handle);
    return true;
}

bool WheelSpeedControl_Enable(WheelSpeedControl_Handle *handle)
{
    if ((handle == NULL) || !handle->initialized ||
        (handle->fault_flags != WHEEL_FAULT_NONE) || !handle->supply_ok ||
        !handle->temperature_ok || !handle->current_ok)
    {
        return false;
    }

    Wheel_ClearRuntime(handle);
    if (TB6612_WakeUp(handle->config.driver) != TB6612_STATUS_OK)
    {
        Wheel_LatchFault(handle, WHEEL_FAULT_DRIVER);
        return false;
    }
    handle->enabled = true;
    return true;
}

void WheelSpeedControl_Reset(WheelSpeedControl_Handle *handle)
{
    if ((handle == NULL) || !handle->initialized)
    {
        return;
    }
    Wheel_ClearRuntime(handle);
}

void WheelSpeedControl_Disable(WheelSpeedControl_Handle *handle, bool brake)
{
    if ((handle == NULL) || !handle->initialized)
    {
        return;
    }

    handle->enabled = false;
    Wheel_ClearRuntime(handle);
    (void)TB6612_StopAll(handle->config.driver,
                         brake ? TB6612_STOP_BRAKE : TB6612_STOP_COAST);
}

void WheelSpeedControl_SetSafetyInputs(WheelSpeedControl_Handle *handle,
                                       bool supply_ok,
                                       bool temperature_ok,
                                       bool current_ok)
{
    uint32_t faults = WHEEL_FAULT_NONE;

    if ((handle == NULL) || !handle->initialized)
    {
        return;
    }

    handle->supply_ok = supply_ok;
    handle->temperature_ok = temperature_ok;
    handle->current_ok = current_ok;
    if (!supply_ok)
    {
        faults |= WHEEL_FAULT_SUPPLY;
    }
    if (!temperature_ok)
    {
        faults |= WHEEL_FAULT_OVER_TEMPERATURE;
    }
    if (!current_ok)
    {
        faults |= WHEEL_FAULT_OVER_CURRENT;
    }
    Wheel_LatchFault(handle, faults);
}

bool WheelSpeedControl_ClearFaults(WheelSpeedControl_Handle *handle)
{
    if ((handle == NULL) || !handle->initialized || !handle->supply_ok ||
        !handle->temperature_ok || !handle->current_ok)
    {
        return false;
    }

    handle->fault_flags = WHEEL_FAULT_NONE;
    handle->enabled = false;
    Wheel_ClearRuntime(handle);
    return true;
}

uint32_t WheelSpeedControl_GetFaults(const WheelSpeedControl_Handle *handle)
{
    return ((handle != NULL) && handle->initialized)
               ? handle->fault_flags
               : WHEEL_FAULT_DRIVER;
}

WheelSpeedControl_MotionState WheelSpeedControl_GetMotionState(
    const WheelSpeedControl_Handle *handle,
    WheelSpeedControl_WheelId wheel)
{
    if ((handle == NULL) || !handle->initialized || !Wheel_IsValidId(wheel))
    {
        return WHEEL_MOTION_FAULT;
    }
    return handle->motion_state[wheel];
}

float WheelSpeedControl_GetAppliedDuty(const WheelSpeedControl_Handle *handle,
                                       WheelSpeedControl_WheelId wheel)
{
    if ((handle == NULL) || !handle->initialized || !Wheel_IsValidId(wheel))
    {
        return 0.0f;
    }
    return handle->applied_duty[wheel];
}

bool WheelSpeedControl_Update(WheelSpeedControl_Handle *handle,
                              float left_target_mps,
                              float right_target_mps,
                              float left_measured_mps,
                              float right_measured_mps,
                              float dt_s)
{
    float target[WHEEL_SPEED_CONTROL_WHEEL_COUNT] = {
        left_target_mps,
        right_target_mps
    };
    float measured[WHEEL_SPEED_CONTROL_WHEEL_COUNT] = {
        left_measured_mps,
        right_measured_mps
    };
    uint32_t faults = WHEEL_FAULT_NONE;
    uint32_t i;
    TB6612_StatusTypeDef driver_status;

    if ((handle == NULL) || !handle->initialized || !handle->enabled ||
        (dt_s <= 0.0f) || (handle->fault_flags != WHEEL_FAULT_NONE))
    {
        return false;
    }

    if (!TB6612_IsReady(handle->config.driver))
    {
        return (TB6612_SetSignedDuties(handle->config.driver, 0, 0) ==
                TB6612_STATUS_OK);
    }

    for (i = 0U; i < WHEEL_SPEED_CONTROL_WHEEL_COUNT; ++i)
    {
        handle->requested_duty[i] =
            Wheel_CalculateRequestedDuty(handle,
                                          i,
                                          target[i],
                                          measured[i],
                                          dt_s);
        Wheel_UpdateMotionState(handle, i, measured[i], dt_s);
        faults |= Wheel_UpdateStallDetection(handle,
                                              i,
                                              target[i],
                                              measured[i],
                                              dt_s);
    }

    if (faults != WHEEL_FAULT_NONE)
    {
        Wheel_LatchFault(handle, faults);
        return false;
    }

    driver_status = TB6612_SetSignedDuties(
        handle->config.driver,
        Wheel_ToInteger(handle->applied_duty[WHEEL_SPEED_LEFT]),
        Wheel_ToInteger(handle->applied_duty[WHEEL_SPEED_RIGHT]));
    if (driver_status != TB6612_STATUS_OK)
    {
        Wheel_LatchFault(handle, WHEEL_FAULT_DRIVER);
        return false;
    }
    return true;
}
