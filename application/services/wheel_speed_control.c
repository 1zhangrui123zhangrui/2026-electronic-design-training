#include "wheel_speed_control.h"

static float Wheel_Abs(float v) { return v < 0.0f ? -v : v; }
static float Wheel_Clamp(float v, float limit)
{
    if (v > limit) return limit;
    if (v < -limit) return -limit;
    return v;
}
static int16_t Wheel_ToInteger(float v)
{
    return (int16_t)(v >= 0.0f ? v + 0.5f : v - 0.5f);
}

bool WheelSpeedControl_Init(WheelSpeedControl_Handle *h, const WheelSpeedControl_Config *c)
{
    if (h == 0 || c == 0 || c->driver == 0 || !c->driver->initialized ||
        c->feedforward_duty_per_mps < 0.0f || c->minimum_effective_duty < 0.0f ||
        c->minimum_effective_duty > 100.0f || c->stop_speed_threshold_mps < 0.0f ||
        c->max_duty <= 0.0f || c->max_duty > 100.0f) return false;
    h->config = *c;
    if (!PID_Init(&h->left_pid, &c->left_pid) || !PID_Init(&h->right_pid, &c->right_pid)) return false;
    h->left_output_duty = h->right_output_duty = 0.0f;
    h->enabled = false;
    h->initialized = true;
    return true;
}

bool WheelSpeedControl_Enable(WheelSpeedControl_Handle *h)
{
    if (h == 0 || !h->initialized) return false;
    WheelSpeedControl_Reset(h);
    h->enabled = true;
    return true;
}

void WheelSpeedControl_Reset(WheelSpeedControl_Handle *h)
{
    if (h == 0) return;
    PID_Reset(&h->left_pid);
    PID_Reset(&h->right_pid);
    h->left_output_duty = h->right_output_duty = 0.0f;
}

void WheelSpeedControl_Disable(WheelSpeedControl_Handle *h, bool brake)
{
    if (h == 0 || !h->initialized) return;
    h->enabled = false;
    WheelSpeedControl_Reset(h);
    (void)TB6612_StopAll(h->config.driver, brake ? TB6612_STOP_BRAKE : TB6612_STOP_COAST);
}

static float Wheel_Output(PID_Handle *pid, const WheelSpeedControl_Config *c,
                          float target, float measured, float dt_s)
{
    float output;
    if (Wheel_Abs(target) <= c->stop_speed_threshold_mps) {
        PID_Reset(pid);
        return 0.0f;
    }
    output = PID_Update(pid, target, measured, dt_s) + c->feedforward_duty_per_mps * target;
    output = Wheel_Clamp(output, c->max_duty);
    if (output > 0.0f && output < c->minimum_effective_duty) output = c->minimum_effective_duty;
    if (output < 0.0f && output > -c->minimum_effective_duty) output = -c->minimum_effective_duty;
    return output;
}

bool WheelSpeedControl_Update(WheelSpeedControl_Handle *h, float left_target,
                              float right_target, float left_measured,
                              float right_measured, float dt_s)
{
    if (h == 0 || !h->initialized || !h->enabled || dt_s <= 0.0f) return false;
    h->left_output_duty = Wheel_Output(&h->left_pid, &h->config,
                                       left_target, left_measured, dt_s);
    h->right_output_duty = Wheel_Output(&h->right_pid, &h->config,
                                        right_target, right_measured, dt_s);
    return TB6612_SetSignedDuties(h->config.driver,
                                  Wheel_ToInteger(h->left_output_duty),
                                  Wheel_ToInteger(h->right_output_duty)) == TB6612_STATUS_OK;
}
