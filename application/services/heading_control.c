#include "heading_control.h"
#include "angle_math.h"

static float Heading_Clamp(float v, float limit)
{
    if (v > limit) return limit;
    if (v < -limit) return -limit;
    return v;
}

bool HeadingControl_Init(HeadingControl_Handle *h, const HeadingControl_Config *c)
{
    if (h == 0 || c == 0 || c->max_correction_mps <= 0.0f ||
        c->max_wheel_speed_mps <= 0.0f || !PID_Init(&h->pid, &c->pid)) return false;
    h->config = *c;
    h->target_yaw_deg = h->yaw_error_deg = h->correction_mps = 0.0f;
    h->active = false;
    h->initialized = true;
    return true;
}

void HeadingControl_Start(HeadingControl_Handle *h, float current_yaw_deg)
{
    if (h == 0 || !h->initialized) return;
    h->target_yaw_deg = Angle_Wrap180(current_yaw_deg);
    h->yaw_error_deg = h->correction_mps = 0.0f;
    PID_Reset(&h->pid);
    h->active = true;
}

void HeadingControl_Stop(HeadingControl_Handle *h)
{
    if (h == 0) return;
    h->active = false;
    h->correction_mps = 0.0f;
    PID_Reset(&h->pid);
}

bool HeadingControl_Update(HeadingControl_Handle *h, float base_speed,
                           float current_yaw, float dt_s, float *left, float *right)
{
    if (h == 0 || left == 0 || right == 0 || !h->initialized || dt_s <= 0.0f) return false;
    if (!h->active || base_speed == 0.0f) {
        *left = base_speed;
        *right = base_speed;
        return true;
    }
    h->yaw_error_deg = Angle_ShortestError(h->target_yaw_deg, current_yaw);
    h->correction_mps = Heading_Clamp(PID_UpdateError(&h->pid, h->yaw_error_deg, dt_s),
                                      h->config.max_correction_mps);
    *left = Heading_Clamp(base_speed - h->correction_mps, h->config.max_wheel_speed_mps);
    *right = Heading_Clamp(base_speed + h->correction_mps, h->config.max_wheel_speed_mps);
    return true;
}
