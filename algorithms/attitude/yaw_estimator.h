#ifndef YAW_ESTIMATOR_H
#define YAW_ESTIMATOR_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>

typedef struct {
    float gyro_deadband_dps;
    float stationary_threshold_dps;
    float bias_adaptation_rate;
    float max_dt_s;
} YawEstimator_Config;

typedef struct {
    YawEstimator_Config config;
    float yaw_deg;
    float yaw_unwrapped_deg;
    float residual_bias_dps;
    float yaw_rate_dps;
    bool initialized;
} YawEstimator_Handle;

bool YawEstimator_Init(YawEstimator_Handle *handle, const YawEstimator_Config *config);
void YawEstimator_Reset(YawEstimator_Handle *handle, float initial_yaw_deg);
bool YawEstimator_Update(YawEstimator_Handle *handle, float gyro_z_dps,
                         bool vehicle_stationary, float dt_s);

#ifdef __cplusplus
}
#endif
#endif
