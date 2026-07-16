#include "imu_motion_analysis.h"

#include <math.h>
#include <string.h>

#define IMU_PI         3.14159265358979323846f
#define IMU_DEG_TO_RAD (IMU_PI / 180.0f)
#define IMU_RAD_TO_DEG (180.0f / IMU_PI)
#define IMU_MIN_NORM   0.000001f

static float IMU_Abs(float value)
{
    return value < 0.0f ? -value : value;
}

static float IMU_Clamp(float value, float minimum, float maximum)
{
    if (value < minimum) return minimum;
    if (value > maximum) return maximum;
    return value;
}

static float IMU_Wrap180(float angle_deg)
{
    float value = fmodf(angle_deg + 180.0f, 360.0f);
    if (value < 0.0f) value += 360.0f;
    return value - 180.0f;
}

static uint32_t IMU_SecondsToMilliseconds(float dt_s)
{
    float value = dt_s * 1000.0f;
    if (value < 1.0f) return 1U;
    if (value > 1000.0f) return 1000U;
    return (uint32_t)(value + 0.5f);
}

static void IMU_Notify(IMU_MotionHandle *handle, IMU_MotionEvent event)
{
    if (handle->callback != NULL) {
        handle->callback(handle, event, handle->callback_context);
    }
}

static uint32_t IMU_HealthFlags(const IMU_MotionHealth *health)
{
    return (health->stationary ? 1UL : 0UL) |
           (health->accel_trusted ? 2UL : 0UL) |
           (health->external_heading_valid ? 4UL : 0UL) |
           (health->external_heading_disturbed ? 8UL : 0UL) |
           (health->sample_dropped ? 16UL : 0UL) |
           (health->dt_abnormal ? 32UL : 0UL) |
           (health->gyro_saturated ? 64UL : 0UL) |
           (health->calibration_valid ? 128UL : 0UL) |
           (health->temperature_compensated ? 256UL : 0UL) |
           (health->bias_tracking_active ? 512UL : 0UL);
}

static bool IMU_ValidConfig(const IMU_MotionConfig *config)
{
    return config->attitude_kp >= 0.0f && config->attitude_ki >= 0.0f &&
           config->integral_limit_dps >= 0.0f &&
           config->accel_trust_min_g > 0.0f &&
           config->accel_trust_max_g > config->accel_trust_min_g &&
           config->max_dt_s > 0.0f &&
           config->dt_tolerance_fraction > 0.0f &&
           config->dt_tolerance_fraction < 1.0f &&
           config->external_heading_gain >= 0.0f &&
           config->external_heading_max_correction_dps > 0.0f &&
           config->external_heading_max_accuracy_deg > 0.0f &&
           config->external_heading_timeout_ms > 0U &&
           config->tilt_enter_deg > 0.0f &&
           config->tilt_exit_deg >= 0.0f &&
           config->tilt_exit_deg < config->tilt_enter_deg &&
           config->vibration_highpass_tau_s > 0.0f &&
           config->vibration_rms_tau_s > 0.0f &&
           config->vibration_light_g >= 0.0f &&
           config->vibration_medium_g > config->vibration_light_g &&
           config->vibration_strong_g > config->vibration_medium_g &&
           config->stationary_gyro_dps > 0.0f &&
           config->stationary_accel_error_g > 0.0f &&
           config->stationary_vibration_g > 0.0f;
}

static void IMU_UpdateEuler(IMU_MotionHandle *handle)
{
    float q0 = handle->quaternion[0];
    float q1 = handle->quaternion[1];
    float q2 = handle->quaternion[2];
    float q3 = handle->quaternion[3];
    uint32_t i;

    handle->state.roll_deg =
        atan2f(2.0f * (q0 * q1 + q2 * q3),
               1.0f - 2.0f * (q1 * q1 + q2 * q2)) * IMU_RAD_TO_DEG;
    handle->state.pitch_deg =
        asinf(IMU_Clamp(2.0f * (q0 * q2 - q3 * q1), -1.0f, 1.0f)) *
        IMU_RAD_TO_DEG;
    handle->state.yaw_deg = IMU_Wrap180(
        atan2f(2.0f * (q0 * q3 + q1 * q2),
               1.0f - 2.0f * (q2 * q2 + q3 * q3)) * IMU_RAD_TO_DEG);
    for (i = 0U; i < 4U; ++i) {
        handle->state.quaternion[i] = handle->quaternion[i];
    }
}

static void IMU_SeedAttitude(IMU_MotionHandle *handle,
                             const float accel_g[3])
{
    float roll = atan2f(accel_g[1], accel_g[2]);
    float pitch = atan2f(-accel_g[0],
                         sqrtf(accel_g[1] * accel_g[1] +
                               accel_g[2] * accel_g[2]));
    float cr = cosf(roll * 0.5f);
    float sr = sinf(roll * 0.5f);
    float cp = cosf(pitch * 0.5f);
    float sp = sinf(pitch * 0.5f);

    handle->quaternion[0] = cr * cp;
    handle->quaternion[1] = sr * cp;
    handle->quaternion[2] = cr * sp;
    handle->quaternion[3] = -sr * sp;
    handle->state.accel_roll_deg = roll * IMU_RAD_TO_DEG;
    handle->state.accel_pitch_deg = pitch * IMU_RAD_TO_DEG;
    memcpy(handle->accel_lowpass_g, accel_g,
           sizeof(handle->accel_lowpass_g));
    handle->attitude_seeded = true;
    IMU_UpdateEuler(handle);
}

static void IMU_NormalizeQuaternion(float quaternion[4])
{
    float norm = sqrtf(quaternion[0] * quaternion[0] +
                       quaternion[1] * quaternion[1] +
                       quaternion[2] * quaternion[2] +
                       quaternion[3] * quaternion[3]);
    uint32_t i;
    if (norm < IMU_MIN_NORM) {
        quaternion[0] = 1.0f;
        quaternion[1] = 0.0f;
        quaternion[2] = 0.0f;
        quaternion[3] = 0.0f;
        return;
    }
    for (i = 0U; i < 4U; ++i) quaternion[i] /= norm;
}

static void IMU_UpdateAttitude(IMU_MotionHandle *handle,
                               const float accel_g[3],
                               const float gyro_dps[3],
                               float accel_norm, float dt_s)
{
    float gyro[3] = {
        gyro_dps[0] * IMU_DEG_TO_RAD,
        gyro_dps[1] * IMU_DEG_TO_RAD,
        gyro_dps[2] * IMU_DEG_TO_RAD};
    float q0 = handle->quaternion[0];
    float q1 = handle->quaternion[1];
    float q2 = handle->quaternion[2];
    float q3 = handle->quaternion[3];
    float qdot[4];
    float maximum_deviation =
        handle->config.accel_trust_max_g - 1.0f;
    float lower_deviation = 1.0f - handle->config.accel_trust_min_g;
    float correction_weight;
    bool trusted;

    if (lower_deviation > maximum_deviation) maximum_deviation = lower_deviation;
    correction_weight = 1.0f -
        IMU_Abs(accel_norm - 1.0f) / maximum_deviation;
    correction_weight = IMU_Clamp(correction_weight, 0.0f, 1.0f);
    trusted = accel_norm >= handle->config.accel_trust_min_g &&
              accel_norm <= handle->config.accel_trust_max_g;
    if (!trusted) correction_weight = 0.0f;
    handle->state.accel_correction_weight = correction_weight;
    handle->state.accel_correction_active = correction_weight > 0.0f;
    handle->health.accel_trusted = correction_weight >= 0.5f;

    if (correction_weight > 0.0f && accel_norm > IMU_MIN_NORM) {
        float ax = accel_g[0] / accel_norm;
        float ay = accel_g[1] / accel_norm;
        float az = accel_g[2] / accel_norm;
        float vx = 2.0f * (q1 * q3 - q0 * q2);
        float vy = 2.0f * (q0 * q1 + q2 * q3);
        float vz = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;
        float error[3] = {
            ay * vz - az * vy,
            az * vx - ax * vz,
            ax * vy - ay * vx};
        uint32_t i;

        for (i = 0U; i < 3U; ++i) {
            handle->gyro_integral[i] +=
                correction_weight * handle->config.attitude_ki *
                error[i] * dt_s;
            handle->gyro_integral[i] = IMU_Clamp(
                handle->gyro_integral[i],
                -handle->config.integral_limit_dps * IMU_DEG_TO_RAD,
                handle->config.integral_limit_dps * IMU_DEG_TO_RAD);
            gyro[i] += correction_weight * handle->config.attitude_kp *
                       error[i] + handle->gyro_integral[i];
        }
    }

    qdot[0] = 0.5f * (-q1 * gyro[0] - q2 * gyro[1] - q3 * gyro[2]);
    qdot[1] = 0.5f * ( q0 * gyro[0] + q2 * gyro[2] - q3 * gyro[1]);
    qdot[2] = 0.5f * ( q0 * gyro[1] - q1 * gyro[2] + q3 * gyro[0]);
    qdot[3] = 0.5f * ( q0 * gyro[2] + q1 * gyro[1] - q2 * gyro[0]);
    handle->quaternion[0] += qdot[0] * dt_s;
    handle->quaternion[1] += qdot[1] * dt_s;
    handle->quaternion[2] += qdot[2] * dt_s;
    handle->quaternion[3] += qdot[3] * dt_s;
    IMU_NormalizeQuaternion(handle->quaternion);
    IMU_UpdateEuler(handle);
}

static void IMU_ApplyExternalHeading(IMU_MotionHandle *handle,
                                     float dt_s, uint32_t timestamp_ms)
{
    IMU_ExternalHeading *heading = &handle->external_heading;
    bool fresh = heading->valid && heading->source != IMU_HEADING_NONE &&
        (uint32_t)(timestamp_ms - heading->timestamp_ms) <=
            handle->config.external_heading_timeout_ms;
    bool accurate = heading->accuracy_deg <=
        handle->config.external_heading_max_accuracy_deg;

    handle->health.external_heading_disturbed = heading->disturbed;
    handle->health.external_heading_valid =
        fresh && accurate && !heading->disturbed;
    if (!handle->health.external_heading_valid ||
        handle->config.external_heading_gain <= 0.0f) {
        return;
    }

    {
        float error = IMU_Wrap180(heading->heading_deg -
                                  handle->state.yaw_deg);
        float correction_rate = IMU_Clamp(
            handle->config.external_heading_gain * error,
            -handle->config.external_heading_max_correction_dps,
            handle->config.external_heading_max_correction_dps);
        float half_angle = 0.5f * correction_rate * dt_s * IMU_DEG_TO_RAD;
        float c = cosf(half_angle);
        float s = sinf(half_angle);
        float q0 = handle->quaternion[0];
        float q1 = handle->quaternion[1];
        float q2 = handle->quaternion[2];
        float q3 = handle->quaternion[3];
        handle->quaternion[0] = c * q0 - s * q3;
        handle->quaternion[1] = c * q1 - s * q2;
        handle->quaternion[2] = c * q2 + s * q1;
        handle->quaternion[3] = c * q3 + s * q0;
        IMU_NormalizeQuaternion(handle->quaternion);
        IMU_UpdateEuler(handle);
    }
}

static IMU_TiltDirection IMU_GetTiltDirection(float roll, float pitch)
{
    if (IMU_Abs(roll) >= IMU_Abs(pitch)) {
        return roll >= 0.0f ? IMU_TILT_ROLL_POSITIVE
                            : IMU_TILT_ROLL_NEGATIVE;
    }
    return pitch >= 0.0f ? IMU_TILT_PITCH_POSITIVE
                         : IMU_TILT_PITCH_NEGATIVE;
}

static void IMU_UpdateTilt(IMU_MotionHandle *handle, uint32_t dt_ms)
{
    float maximum = IMU_Abs(handle->state.roll_deg);
    bool previous = handle->state.tilted;
    float pitch = IMU_Abs(handle->state.pitch_deg);
    if (pitch > maximum) maximum = pitch;

    if (!handle->state.tilted) {
        if (maximum >= handle->config.tilt_enter_deg) {
            handle->tilt_candidate_ms += dt_ms;
            if (handle->tilt_candidate_ms >= handle->config.tilt_hold_ms) {
                handle->state.tilted = true;
                handle->state.tilt_direction = IMU_GetTiltDirection(
                    handle->state.roll_deg, handle->state.pitch_deg);
                handle->tilt_candidate_ms = 0U;
            }
        } else {
            handle->tilt_candidate_ms = 0U;
        }
    } else if (maximum <= handle->config.tilt_exit_deg) {
        handle->state.tilted = false;
        handle->state.tilt_direction = IMU_TILT_NONE;
        handle->tilt_candidate_ms = 0U;
    } else {
        handle->state.tilt_direction = IMU_GetTiltDirection(
            handle->state.roll_deg, handle->state.pitch_deg);
    }
    if (previous != handle->state.tilted) {
        IMU_Notify(handle, IMU_MOTION_EVENT_TILT_CHANGED);
    }
}

static void IMU_UpdateVibration(IMU_MotionHandle *handle,
                                const float accel_g[3], float dt_s)
{
    float lowpass_alpha =
        dt_s / (handle->config.vibration_highpass_tau_s + dt_s);
    float rms_alpha = dt_s /
        (handle->config.vibration_rms_tau_s + dt_s);
    float residual_squared = 0.0f;
    IMU_VibrationLevel previous = handle->state.vibration_level;
    uint32_t i;

    for (i = 0U; i < 3U; ++i) {
        float residual;
        handle->accel_lowpass_g[i] +=
            lowpass_alpha * (accel_g[i] - handle->accel_lowpass_g[i]);
        residual = accel_g[i] - handle->accel_lowpass_g[i];
        residual_squared += residual * residual;
    }
    handle->state.vibration_instant_g = sqrtf(residual_squared);
    handle->vibration_mean_square +=
        rms_alpha * (residual_squared - handle->vibration_mean_square);
    if (handle->vibration_mean_square < 0.0f) {
        handle->vibration_mean_square = 0.0f;
    }
    handle->state.vibration_rms_g = sqrtf(handle->vibration_mean_square);

    if (handle->state.vibration_rms_g >=
        handle->config.vibration_strong_g) {
        handle->state.vibration_level = IMU_VIBRATION_STRONG;
    } else if (handle->state.vibration_rms_g >=
               handle->config.vibration_medium_g) {
        handle->state.vibration_level = IMU_VIBRATION_MEDIUM;
    } else if (handle->state.vibration_rms_g >=
               handle->config.vibration_light_g) {
        handle->state.vibration_level = IMU_VIBRATION_LIGHT;
    } else {
        handle->state.vibration_level = IMU_VIBRATION_QUIET;
    }
    if (previous != handle->state.vibration_level) {
        IMU_Notify(handle, IMU_MOTION_EVENT_VIBRATION_CHANGED);
    }
}

static void IMU_UpdateStationaryFallback(IMU_MotionHandle *handle,
                                         uint32_t dt_ms)
{
    bool candidate =
        handle->state.angular_rate_dps <=
            handle->config.stationary_gyro_dps &&
        IMU_Abs(handle->state.accel_norm_g - 1.0f) <=
            handle->config.stationary_accel_error_g &&
        handle->state.vibration_rms_g <=
            handle->config.stationary_vibration_g;
    bool previous = handle->state.stationary;

    if (candidate) {
        handle->stationary_candidate_ms += dt_ms;
        if (handle->stationary_candidate_ms >=
            handle->config.stationary_hold_ms) {
            handle->state.stationary = true;
        }
    } else {
        handle->stationary_candidate_ms = 0U;
        handle->state.stationary = false;
    }
    handle->health.stationary = handle->state.stationary;
    if (previous != handle->state.stationary) {
        IMU_Notify(handle, IMU_MOTION_EVENT_STATIONARY_CHANGED);
    }
}

static void IMU_UpdateConfidence(IMU_MotionHandle *handle)
{
    float confidence = 1.0f;
    if (!handle->health.accel_trusted) confidence -= 0.20f;
    if (handle->health.dt_abnormal) confidence -= 0.25f;
    if (handle->health.sample_dropped) confidence -= 0.20f;
    if (handle->health.gyro_saturated) confidence -= 0.30f;
    if (!handle->health.calibration_valid) confidence -= 0.10f;
    handle->health.confidence = IMU_Clamp(confidence, 0.0f, 1.0f);
    handle->health.yaw_confidence = handle->health.confidence;
    if (!handle->health.external_heading_valid) {
        handle->health.yaw_confidence *= 0.65f;
    }
    if (handle->health.external_heading_disturbed) {
        handle->health.yaw_confidence *= 0.5f;
    }
}

void IMU_MotionDefaultConfig(IMU_MotionConfig *config)
{
    if (config == NULL) return;
    memset(config, 0, sizeof(*config));
    IMU_FilterDefaultConfig(&config->filter);
    config->attitude_kp = 2.0f;
    config->attitude_ki = 0.05f;
    config->integral_limit_dps = 2.0f;
    config->accel_trust_min_g = 0.75f;
    config->accel_trust_max_g = 1.25f;
    config->max_dt_s = 0.05f;
    config->dt_tolerance_fraction = 0.35f;
    config->external_heading_gain = 1.5f;
    config->external_heading_max_correction_dps = 30.0f;
    config->external_heading_max_accuracy_deg = 20.0f;
    config->external_heading_timeout_ms = 500U;
    config->tilt_enter_deg = 35.0f;
    config->tilt_exit_deg = 28.0f;
    config->tilt_hold_ms = 200U;
    config->vibration_highpass_tau_s = 0.08f;
    config->vibration_rms_tau_s = 0.25f;
    config->vibration_light_g = 0.03f;
    config->vibration_medium_g = 0.08f;
    config->vibration_strong_g = 0.15f;
    config->stationary_gyro_dps = 1.5f;
    config->stationary_accel_error_g = 0.08f;
    config->stationary_vibration_g = 0.025f;
    config->stationary_hold_ms = 500U;
}

IMU_MotionStatus IMU_MotionInit(IMU_MotionHandle *handle,
                                const IMU_MotionConfig *config)
{
    IMU_MotionConfig normalized;
    if (handle == NULL || config == NULL) return IMU_MOTION_ERROR_NULL;
    normalized = *config;
    if (normalized.filter.sample_rate_hz <= 0.0f) {
        IMU_FilterDefaultConfig(&normalized.filter);
    }
    if (normalized.dt_tolerance_fraction <= 0.0f) {
        normalized.dt_tolerance_fraction = 0.35f;
    }
    if (normalized.external_heading_max_correction_dps <= 0.0f) {
        normalized.external_heading_max_correction_dps = 30.0f;
    }
    if (normalized.external_heading_max_accuracy_deg <= 0.0f) {
        normalized.external_heading_max_accuracy_deg = 20.0f;
    }
    if (normalized.external_heading_timeout_ms == 0U) {
        normalized.external_heading_timeout_ms = 500U;
    }
    if (!IMU_ValidConfig(&normalized)) return IMU_MOTION_ERROR_PARAM;
    memset(handle, 0, sizeof(*handle));
    handle->config = normalized;
    if (IMU_FilterInit(&handle->filter, &normalized.filter) != IMU_FILTER_OK) {
        return IMU_MOTION_ERROR_FILTER;
    }
    handle->quaternion[0] = 1.0f;
    handle->state.quaternion[0] = 1.0f;
    handle->state.tilt_direction = IMU_TILT_NONE;
    handle->state.vibration_level = IMU_VIBRATION_QUIET;
    handle->health.filter_active = normalized.filter.median_enabled ||
        normalized.filter.lowpass_enabled || normalized.filter.notch_enabled;
    handle->external_heading.source = IMU_HEADING_NONE;
    handle->initialized = true;
    return IMU_MOTION_OK;
}

void IMU_MotionReset(IMU_MotionHandle *handle)
{
    IMU_MotionConfig config;
    IMU_MotionEventCallback callback;
    void *context;
    if (handle == NULL || !handle->initialized) return;
    config = handle->config;
    callback = handle->callback;
    context = handle->callback_context;
    (void)IMU_MotionInit(handle, &config);
    handle->callback = callback;
    handle->callback_context = context;
}

IMU_MotionStatus IMU_MotionUpdate(IMU_MotionHandle *handle,
                                  const float accel_g[3],
                                  const float gyro_dps[3],
                                  float dt_s, uint32_t timestamp_ms)
{
    float accel_norm;
    float gyro_norm;
    float expected_dt;
    float tolerance;
    uint32_t dt_ms;
    uint32_t health_before;
    if (handle == NULL || accel_g == NULL || gyro_dps == NULL) {
        return IMU_MOTION_ERROR_NULL;
    }
    if (!handle->initialized) return IMU_MOTION_ERROR_PARAM;
    health_before = IMU_HealthFlags(&handle->health);
    expected_dt = 1.0f / handle->config.filter.sample_rate_hz;
    tolerance = expected_dt * handle->config.dt_tolerance_fraction;
    handle->health.dt_abnormal =
        dt_s <= 0.0f || dt_s > handle->config.max_dt_s ||
        IMU_Abs(dt_s - expected_dt) > tolerance;
    if (dt_s <= 0.0f || dt_s > handle->config.max_dt_s) {
        handle->health.dt_anomaly_count++;
        IMU_UpdateConfidence(handle);
        return IMU_MOTION_ERROR_DT;
    }
    if (handle->health.dt_abnormal) handle->health.dt_anomaly_count++;

    if (IMU_FilterProcess(&handle->filter, accel_g, gyro_dps,
                          handle->state.filtered_accel_g,
                          handle->state.filtered_gyro_dps) != IMU_FILTER_OK) {
        return IMU_MOTION_ERROR_FILTER;
    }
    accel_norm = sqrtf(
        handle->state.filtered_accel_g[0] *
            handle->state.filtered_accel_g[0] +
        handle->state.filtered_accel_g[1] *
            handle->state.filtered_accel_g[1] +
        handle->state.filtered_accel_g[2] *
            handle->state.filtered_accel_g[2]);
    gyro_norm = sqrtf(
        handle->state.filtered_gyro_dps[0] *
            handle->state.filtered_gyro_dps[0] +
        handle->state.filtered_gyro_dps[1] *
            handle->state.filtered_gyro_dps[1] +
        handle->state.filtered_gyro_dps[2] *
            handle->state.filtered_gyro_dps[2]);
    if (!handle->attitude_seeded) {
        IMU_SeedAttitude(handle, handle->state.filtered_accel_g);
    }

    handle->state.accel_norm_g = accel_norm;
    handle->state.angular_rate_dps = gyro_norm;
    handle->state.accel_roll_deg = atan2f(
        handle->state.filtered_accel_g[1],
        handle->state.filtered_accel_g[2]) * IMU_RAD_TO_DEG;
    handle->state.accel_pitch_deg = atan2f(
        -handle->state.filtered_accel_g[0],
        sqrtf(handle->state.filtered_accel_g[1] *
                  handle->state.filtered_accel_g[1] +
              handle->state.filtered_accel_g[2] *
                  handle->state.filtered_accel_g[2])) * IMU_RAD_TO_DEG;

    IMU_UpdateAttitude(handle, handle->state.filtered_accel_g,
                       handle->state.filtered_gyro_dps, accel_norm, dt_s);
    IMU_ApplyExternalHeading(handle, dt_s, timestamp_ms);
    IMU_UpdateVibration(handle, accel_g, dt_s);
    dt_ms = IMU_SecondsToMilliseconds(dt_s);
    IMU_UpdateTilt(handle, dt_ms);
    if (!handle->driver_sample_update) {
        IMU_UpdateStationaryFallback(handle, dt_ms);
    }
    handle->state.timestamp_ms = timestamp_ms;
    handle->state.sequence++;
    IMU_UpdateConfidence(handle);
    if (health_before != IMU_HealthFlags(&handle->health)) {
        IMU_Notify(handle, IMU_MOTION_EVENT_HEALTH_CHANGED);
    }
    return IMU_MOTION_OK;
}

IMU_MotionStatus IMU_MotionUpdateFromICM42688(
    IMU_MotionHandle *handle, const ICM42688_Data *sample, float dt_s)
{
    IMU_MotionStatus status;
    uint32_t health_before;
    bool sequence_gap;
    bool stationary_before;
    if (handle == NULL || sample == NULL) return IMU_MOTION_ERROR_NULL;
    health_before = IMU_HealthFlags(&handle->health);
    stationary_before = handle->health.stationary;
    if (dt_s <= 0.0f) dt_s = sample->dt_s;
    sequence_gap = handle->last_input_sequence != 0U &&
        sample->sequence != handle->last_input_sequence + 1U;
    handle->health.sample_dropped =
        sample->dropped_samples > 0U || sequence_gap;
    handle->health.gyro_saturated = sample->gyro_saturated;
    handle->health.calibration_valid = sample->calibration_valid;
    handle->health.calibration_flags = sample->calibration_flags;
    handle->health.temperature_compensated =
        sample->temperature_compensated;
    handle->health.bias_tracking_active = sample->runtime_bias_tracking;
    memcpy(handle->health.applied_gyro_bias_dps,
           sample->applied_gyro_bias_dps,
           sizeof(handle->health.applied_gyro_bias_dps));
    if (handle->health.sample_dropped) {
        uint32_t dropped = sample->dropped_samples;
        if (dropped == 0U && sequence_gap) {
            dropped = sample->sequence - handle->last_input_sequence - 1U;
        }
        handle->health.dropped_samples_total += dropped;
    }
    if (sample->gyro_saturated) handle->health.gyro_saturation_count++;
    handle->driver_sample_update = true;
    status = IMU_MotionUpdate(handle, sample->accel_g, sample->gyro_dps,
                              dt_s, sample->timestamp_ms);
    handle->driver_sample_update = false;
    handle->last_input_sequence = sample->sequence;
    handle->state.stationary = sample->stationary;
    handle->health.stationary = sample->stationary;
    if (stationary_before != sample->stationary) {
        IMU_Notify(handle, IMU_MOTION_EVENT_STATIONARY_CHANGED);
    }
    IMU_UpdateConfidence(handle);
    if (health_before != IMU_HealthFlags(&handle->health)) {
        IMU_Notify(handle, IMU_MOTION_EVENT_HEALTH_CHANGED);
    }
    return status;
}

IMU_MotionStatus IMU_MotionUpdateSample(
    IMU_MotionHandle *handle, const ICM42688_Data *sample)
{
    if (sample == NULL) return IMU_MOTION_ERROR_NULL;
    return IMU_MotionUpdateFromICM42688(handle, sample, sample->dt_s);
}

void IMU_MotionSetExternalHeading(IMU_MotionHandle *handle,
                                  IMU_HeadingSource source,
                                  float heading_deg, float accuracy_deg,
                                  bool disturbed, uint32_t timestamp_ms)
{
    if (handle == NULL) return;
    if (source == IMU_HEADING_NONE || !isfinite(heading_deg) ||
        !isfinite(accuracy_deg) || accuracy_deg < 0.0f) {
        handle->health.external_heading_reject_count++;
        return;
    }
    handle->external_heading.source = source;
    handle->external_heading.heading_deg = IMU_Wrap180(heading_deg);
    handle->external_heading.accuracy_deg = accuracy_deg;
    handle->external_heading.timestamp_ms = timestamp_ms;
    handle->external_heading.disturbed = disturbed;
    handle->external_heading.valid = true;
    if (disturbed ||
        accuracy_deg > handle->config.external_heading_max_accuracy_deg) {
        handle->health.external_heading_reject_count++;
    }
}

void IMU_MotionClearExternalHeading(IMU_MotionHandle *handle)
{
    if (handle == NULL) return;
    memset(&handle->external_heading, 0, sizeof(handle->external_heading));
    handle->external_heading.source = IMU_HEADING_NONE;
    handle->health.external_heading_valid = false;
    handle->health.external_heading_disturbed = false;
}

const IMU_MotionState *IMU_MotionGetState(const IMU_MotionHandle *handle)
{
    return handle == NULL ? NULL : &handle->state;
}

const IMU_MotionHealth *IMU_MotionGetHealth(const IMU_MotionHandle *handle)
{
    return handle == NULL ? NULL : &handle->health;
}

void IMU_MotionSetEventCallback(IMU_MotionHandle *handle,
                                IMU_MotionEventCallback callback,
                                void *user_context)
{
    if (handle == NULL) return;
    handle->callback = callback;
    handle->callback_context = user_context;
}

bool IMU_MotionIsTilted(const IMU_MotionHandle *handle)
{
    return handle != NULL && handle->initialized && handle->state.tilted;
}

bool IMU_MotionIsStationary(const IMU_MotionHandle *handle)
{
    return handle != NULL && handle->initialized && handle->health.stationary;
}

float IMU_MotionGetRoll(const IMU_MotionHandle *handle)
{
    return handle == NULL ? 0.0f : handle->state.roll_deg;
}

float IMU_MotionGetPitch(const IMU_MotionHandle *handle)
{
    return handle == NULL ? 0.0f : handle->state.pitch_deg;
}

float IMU_MotionGetYaw(const IMU_MotionHandle *handle)
{
    return handle == NULL ? 0.0f : handle->state.yaw_deg;
}

float IMU_MotionGetVibration(const IMU_MotionHandle *handle)
{
    return handle == NULL ? 0.0f : handle->state.vibration_rms_g;
}
