#include "speed_estimator.h"

#define SPEED_TWO_PI 6.28318530718f

static float Speed_Abs(float value)
{
    return (value < 0.0f) ? -value : value;
}

static bool Speed_IsValidWheel(SpeedEstimator_WheelId wheel)
{
    return ((wheel == SPEED_ESTIMATOR_LEFT) ||
            (wheel == SPEED_ESTIMATOR_RIGHT));
}

bool SpeedEstimator_Init(SpeedEstimator_Handle *handle,
                         const SpeedEstimator_Config *config)
{
    uint32_t i;

    if ((handle == NULL) || (config == NULL) ||
        (config->low_pass_cutoff_hz < 0.0f) ||
        (config->max_valid_speed_mps <= 0.0f))
    {
        return false;
    }

    for (i = 0U; i < SPEED_ESTIMATOR_WHEEL_COUNT; ++i)
    {
        if ((config->wheel[i].counts_per_wheel_revolution <= 0.0f) ||
            (config->wheel[i].wheel_circumference_m <= 0.0f))
        {
            return false;
        }
    }

    handle->config = *config;
    handle->initialized = true;
    SpeedEstimator_Reset(handle);
    return true;
}

void SpeedEstimator_Reset(SpeedEstimator_Handle *handle)
{
    uint32_t i;

    if (handle == NULL)
    {
        return;
    }

    for (i = 0U; i < SPEED_ESTIMATOR_WHEEL_COUNT; ++i)
    {
        handle->wheel_speed_mps[i] = 0.0f;
        handle->wheel_raw_mps[i] = 0.0f;
        handle->wheel_distance_m[i] = 0.0f;
    }
    handle->car_speed_mps = 0.0f;
    handle->filter_ready = false;
}

bool SpeedEstimator_Update(SpeedEstimator_Handle *handle,
                           int32_t left_delta_count,
                           int32_t right_delta_count,
                           float dt_s)
{
    int32_t delta[SPEED_ESTIMATOR_WHEEL_COUNT] = {
        left_delta_count,
        right_delta_count
    };
    float raw[SPEED_ESTIMATOR_WHEEL_COUNT];
    float alpha;
    uint32_t i;

    if ((handle == NULL) || !handle->initialized || (dt_s <= 0.0f))
    {
        return false;
    }

    for (i = 0U; i < SPEED_ESTIMATOR_WHEEL_COUNT; ++i)
    {
        float meters_per_count =
            handle->config.wheel[i].wheel_circumference_m /
            handle->config.wheel[i].counts_per_wheel_revolution;

        raw[i] = (float)delta[i] * meters_per_count / dt_s;
        if (Speed_Abs(raw[i]) > handle->config.max_valid_speed_mps)
        {
            return false;
        }
    }

    if (handle->config.low_pass_cutoff_hz == 0.0f)
    {
        alpha = 1.0f;
    }
    else
    {
        alpha = (SPEED_TWO_PI * handle->config.low_pass_cutoff_hz * dt_s) /
                (1.0f + SPEED_TWO_PI *
                            handle->config.low_pass_cutoff_hz * dt_s);
    }

    for (i = 0U; i < SPEED_ESTIMATOR_WHEEL_COUNT; ++i)
    {
        float meters_per_count =
            handle->config.wheel[i].wheel_circumference_m /
            handle->config.wheel[i].counts_per_wheel_revolution;

        handle->wheel_raw_mps[i] = raw[i];
        handle->wheel_distance_m[i] += (float)delta[i] * meters_per_count;
        if (!handle->filter_ready)
        {
            handle->wheel_speed_mps[i] = raw[i];
        }
        else
        {
            handle->wheel_speed_mps[i] +=
                alpha * (raw[i] - handle->wheel_speed_mps[i]);
        }
    }

    handle->filter_ready = true;
    handle->car_speed_mps =
        0.5f * (handle->wheel_speed_mps[SPEED_ESTIMATOR_LEFT] +
                handle->wheel_speed_mps[SPEED_ESTIMATOR_RIGHT]);
    return true;
}

float SpeedEstimator_GetWheelSpeed(const SpeedEstimator_Handle *handle,
                                   SpeedEstimator_WheelId wheel)
{
    if ((handle == NULL) || !handle->initialized ||
        !Speed_IsValidWheel(wheel))
    {
        return 0.0f;
    }
    return handle->wheel_speed_mps[wheel];
}

float SpeedEstimator_GetWheelRawSpeed(const SpeedEstimator_Handle *handle,
                                      SpeedEstimator_WheelId wheel)
{
    if ((handle == NULL) || !handle->initialized ||
        !Speed_IsValidWheel(wheel))
    {
        return 0.0f;
    }
    return handle->wheel_raw_mps[wheel];
}

float SpeedEstimator_GetWheelDistance(const SpeedEstimator_Handle *handle,
                                      SpeedEstimator_WheelId wheel)
{
    if ((handle == NULL) || !handle->initialized ||
        !Speed_IsValidWheel(wheel))
    {
        return 0.0f;
    }
    return handle->wheel_distance_m[wheel];
}

float SpeedEstimator_GetCarSpeed(const SpeedEstimator_Handle *handle)
{
    return ((handle != NULL) && handle->initialized)
               ? handle->car_speed_mps
               : 0.0f;
}
