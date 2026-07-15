#include "yaw_estimator.h"
#include "angle_math.h"

static float Yaw_Abs(float value) { return value < 0.0f ? -value : value; }

bool YawEstimator_Init(YawEstimator_Handle *h, const YawEstimator_Config *c)
{
    if (h == 0 || c == 0 || c->gyro_deadband_dps < 0.0f ||
        c->stationary_threshold_dps <= 0.0f || c->bias_adaptation_rate < 0.0f ||
        c->bias_adaptation_rate > 1.0f || c->max_dt_s <= 0.0f) return false;
    h->config = *c;
    h->initialized = true;
    YawEstimator_Reset(h, 0.0f);
    return true;
}

void YawEstimator_Reset(YawEstimator_Handle *h, float initial_yaw_deg)
{
    if (h == 0) return;
    h->yaw_deg = Angle_Wrap180(initial_yaw_deg);
    h->yaw_unwrapped_deg = initial_yaw_deg;
    h->residual_bias_dps = 0.0f;
    h->yaw_rate_dps = 0.0f;
}

bool YawEstimator_Update(YawEstimator_Handle *h, float gyro_z_dps,
                         bool stationary, float dt_s)
{
    float corrected;
    if (h == 0 || !h->initialized || dt_s <= 0.0f || dt_s > h->config.max_dt_s) return false;
    if (stationary && Yaw_Abs(gyro_z_dps - h->residual_bias_dps) < h->config.stationary_threshold_dps) {
        h->residual_bias_dps += h->config.bias_adaptation_rate *
                                (gyro_z_dps - h->residual_bias_dps);
    }
    corrected = gyro_z_dps - h->residual_bias_dps;
    if (Yaw_Abs(corrected) < h->config.gyro_deadband_dps) corrected = 0.0f;
    h->yaw_rate_dps = corrected;
    h->yaw_unwrapped_deg += corrected * dt_s;
    h->yaw_deg = Angle_Wrap180(h->yaw_unwrapped_deg);
    return true;
}
