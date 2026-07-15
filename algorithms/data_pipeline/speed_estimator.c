#include "speed_estimator.h"

#define SPEED_TWO_PI 6.28318530718f

static float Speed_Abs(float value) { return value < 0.0f ? -value : value; }

bool SpeedEstimator_Init(SpeedEstimator_Handle *h, const SpeedEstimator_Config *c)
{
    if (h == 0 || c == 0 || c->counts_per_wheel_revolution <= 0.0f ||
        c->wheel_circumference_m <= 0.0f || c->low_pass_cutoff_hz < 0.0f ||
        c->max_valid_speed_mps <= 0.0f) return false;
    h->config = *c;
    h->initialized = true;
    SpeedEstimator_Reset(h);
    return true;
}

void SpeedEstimator_Reset(SpeedEstimator_Handle *h)
{
    if (h == 0) return;
    h->left_speed_mps = h->right_speed_mps = h->car_speed_mps = 0.0f;
    h->left_raw_mps = h->right_raw_mps = 0.0f;
    h->left_distance_m = h->right_distance_m = 0.0f;
    h->filter_ready = false;
}

bool SpeedEstimator_Update(SpeedEstimator_Handle *h, int32_t left_delta,
                           int32_t right_delta, float dt_s)
{
    float meters_per_count, alpha;
    if (h == 0 || !h->initialized || dt_s <= 0.0f) return false;
    meters_per_count = h->config.wheel_circumference_m /
                       h->config.counts_per_wheel_revolution;
    h->left_raw_mps = (float)left_delta * meters_per_count / dt_s;
    h->right_raw_mps = (float)right_delta * meters_per_count / dt_s;
    if (Speed_Abs(h->left_raw_mps) > h->config.max_valid_speed_mps ||
        Speed_Abs(h->right_raw_mps) > h->config.max_valid_speed_mps) return false;

    h->left_distance_m += (float)left_delta * meters_per_count;
    h->right_distance_m += (float)right_delta * meters_per_count;
    if (h->config.low_pass_cutoff_hz == 0.0f) {
        alpha = 1.0f;
    } else {
        alpha = (SPEED_TWO_PI * h->config.low_pass_cutoff_hz * dt_s) /
                (1.0f + SPEED_TWO_PI * h->config.low_pass_cutoff_hz * dt_s);
    }
    if (!h->filter_ready) {
        h->left_speed_mps = h->left_raw_mps;
        h->right_speed_mps = h->right_raw_mps;
        h->filter_ready = true;
    } else {
        h->left_speed_mps += alpha * (h->left_raw_mps - h->left_speed_mps);
        h->right_speed_mps += alpha * (h->right_raw_mps - h->right_speed_mps);
    }
    h->car_speed_mps = 0.5f * (h->left_speed_mps + h->right_speed_mps);
    return true;
}
