#ifndef SPEED_ESTIMATOR_H
#define SPEED_ESTIMATOR_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    float counts_per_wheel_revolution;
    float wheel_circumference_m;
    float low_pass_cutoff_hz;
    float max_valid_speed_mps;
} SpeedEstimator_Config;

typedef struct {
    SpeedEstimator_Config config;
    float left_speed_mps;
    float right_speed_mps;
    float car_speed_mps;
    float left_raw_mps;
    float right_raw_mps;
    float left_distance_m;
    float right_distance_m;
    bool filter_ready;
    bool initialized;
} SpeedEstimator_Handle;

bool SpeedEstimator_Init(SpeedEstimator_Handle *handle, const SpeedEstimator_Config *config);
void SpeedEstimator_Reset(SpeedEstimator_Handle *handle);
bool SpeedEstimator_Update(SpeedEstimator_Handle *handle,
                           int32_t left_delta_count,
                           int32_t right_delta_count,
                           float dt_s);

#ifdef __cplusplus
}
#endif
#endif
