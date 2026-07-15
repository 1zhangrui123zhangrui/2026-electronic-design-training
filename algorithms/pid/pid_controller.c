#include "pid_controller.h"

static float PID_Clamp(float value, float low, float high)
{
    if (value < low) return low;
    if (value > high) return high;
    return value;
}

bool PID_Init(PID_Handle *h, const PID_Config *c)
{
    if (h == 0 || c == 0 || c->kp < 0.0f || c->ki < 0.0f || c->kd < 0.0f ||
        c->output_min >= c->output_max || c->integrator_min > c->integrator_max ||
        c->derivative_filter_tau < 0.0f) return false;
    h->config = *c;
    h->initialized = true;
    PID_Reset(h);
    return true;
}

void PID_Reset(PID_Handle *h)
{
    if (h == 0) return;
    h->integrator = 0.0f;
    h->previous_error = 0.0f;
    h->previous_measurement = 0.0f;
    h->derivative = 0.0f;
    h->output = 0.0f;
    h->first_update = true;
}

bool PID_SetTunings(PID_Handle *h, float kp, float ki, float kd)
{
    if (h == 0 || !h->initialized || kp < 0.0f || ki < 0.0f || kd < 0.0f) return false;
    h->config.kp = kp;
    h->config.ki = ki;
    h->config.kd = kd;
    return true;
}

static float PID_Calculate(PID_Handle *h, float error, float derivative_input, float dt_s)
{
    float raw_derivative = 0.0f;
    float candidate_integrator;
    float unsaturated;
    float output;

    if (h == 0 || !h->initialized || dt_s <= 0.0f) return 0.0f;
    if (!h->first_update) raw_derivative = derivative_input / dt_s;
    if (h->config.derivative_filter_tau > 0.0f) {
        float alpha = dt_s / (h->config.derivative_filter_tau + dt_s);
        h->derivative += alpha * (raw_derivative - h->derivative);
    } else {
        h->derivative = raw_derivative;
    }

    candidate_integrator = PID_Clamp(h->integrator + h->config.ki * error * dt_s,
                                     h->config.integrator_min,
                                     h->config.integrator_max);
    unsaturated = h->config.kp * error + candidate_integrator + h->config.kd * h->derivative;
    output = PID_Clamp(unsaturated, h->config.output_min, h->config.output_max);

    if (!((unsaturated > h->config.output_max && error > 0.0f) ||
          (unsaturated < h->config.output_min && error < 0.0f))) {
        h->integrator = candidate_integrator;
    } else {
        unsaturated = h->config.kp * error + h->integrator + h->config.kd * h->derivative;
        output = PID_Clamp(unsaturated, h->config.output_min, h->config.output_max);
    }

    h->previous_error = error;
    h->first_update = false;
    h->output = output;
    return output;
}

float PID_Update(PID_Handle *h, float setpoint, float measurement, float dt_s)
{
    float error;
    float derivative_input;
    if (h == 0 || !h->initialized) return 0.0f;
    error = setpoint - measurement;
    derivative_input = h->config.derivative_on_measurement
                           ? -(measurement - h->previous_measurement)
                           : (error - h->previous_error);
    h->previous_measurement = measurement;
    return PID_Calculate(h, error, derivative_input, dt_s);
}

float PID_UpdateError(PID_Handle *h, float error, float dt_s)
{
    if (h == 0 || !h->initialized) return 0.0f;
    return PID_Calculate(h, error, error - h->previous_error, dt_s);
}

float PID_GetOutput(const PID_Handle *h)
{
    return (h != 0 && h->initialized) ? h->output : 0.0f;
}
