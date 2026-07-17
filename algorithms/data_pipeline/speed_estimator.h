#ifndef SPEED_ESTIMATOR_H
#define SPEED_ESTIMATOR_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define SPEED_ESTIMATOR_WHEEL_COUNT 2U

typedef enum
{
    SPEED_ESTIMATOR_LEFT = 0,
    SPEED_ESTIMATOR_RIGHT = 1
} SpeedEstimator_WheelId;

typedef struct
{
    float counts_per_wheel_revolution;
    float wheel_circumference_m;
} SpeedEstimator_WheelConfig;

typedef struct
{
    SpeedEstimator_WheelConfig wheel[SPEED_ESTIMATOR_WHEEL_COUNT];
    float low_pass_cutoff_hz;
    float max_valid_speed_mps;
} SpeedEstimator_Config;

typedef struct
{
    SpeedEstimator_Config config;
    float wheel_speed_mps[SPEED_ESTIMATOR_WHEEL_COUNT];
    float wheel_raw_mps[SPEED_ESTIMATOR_WHEEL_COUNT];
    float wheel_distance_m[SPEED_ESTIMATOR_WHEEL_COUNT];
    float car_speed_mps;
    bool filter_ready;
    bool initialized;
} SpeedEstimator_Handle;

bool SpeedEstimator_Init(SpeedEstimator_Handle *handle,
                         const SpeedEstimator_Config *config);
void SpeedEstimator_Reset(SpeedEstimator_Handle *handle);
bool SpeedEstimator_Update(SpeedEstimator_Handle *handle,
                           int32_t left_delta_count,
                           int32_t right_delta_count,
                           float dt_s);
float SpeedEstimator_GetWheelSpeed(const SpeedEstimator_Handle *handle,
                                   SpeedEstimator_WheelId wheel);
float SpeedEstimator_GetWheelRawSpeed(const SpeedEstimator_Handle *handle,
                                      SpeedEstimator_WheelId wheel);
float SpeedEstimator_GetWheelDistance(const SpeedEstimator_Handle *handle,
                                      SpeedEstimator_WheelId wheel);
float SpeedEstimator_GetCarSpeed(const SpeedEstimator_Handle *handle);

#ifdef __cplusplus
}
#endif
#endif
