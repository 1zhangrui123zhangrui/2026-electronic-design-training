#ifndef IMU_MOTION_ANALYSIS_H
#define IMU_MOTION_ANALYSIS_H

#ifdef __cplusplus
extern "C" {
#endif

#include "icm42688.h"
#include "imu_signal_filter.h"
#include <stdbool.h>
#include <stdint.h>

typedef enum {
    IMU_MOTION_OK = 0,
    IMU_MOTION_ERROR_NULL,
    IMU_MOTION_ERROR_PARAM,
    IMU_MOTION_ERROR_DT,
    IMU_MOTION_ERROR_FILTER
} IMU_MotionStatus;

typedef enum {
    IMU_TILT_NONE = 0,
    IMU_TILT_ROLL_POSITIVE,
    IMU_TILT_ROLL_NEGATIVE,
    IMU_TILT_PITCH_POSITIVE,
    IMU_TILT_PITCH_NEGATIVE
} IMU_TiltDirection;

typedef enum {
    IMU_VIBRATION_QUIET = 0,
    IMU_VIBRATION_LIGHT,
    IMU_VIBRATION_MEDIUM,
    IMU_VIBRATION_STRONG
} IMU_VibrationLevel;

typedef enum {
    IMU_HEADING_NONE = 0,
    IMU_HEADING_MAGNETOMETER,
    IMU_HEADING_DUAL_GNSS,
    IMU_HEADING_VISION,
    IMU_HEADING_UWB,
    IMU_HEADING_ENCODER_MODEL,
    IMU_HEADING_OPTICAL
} IMU_HeadingSource;

typedef enum {
    IMU_MOTION_EVENT_TILT_CHANGED = 0,
    IMU_MOTION_EVENT_VIBRATION_CHANGED,
    IMU_MOTION_EVENT_STATIONARY_CHANGED,
    IMU_MOTION_EVENT_HEALTH_CHANGED
} IMU_MotionEvent;

typedef struct {
    IMU_FilterConfig filter;
    float attitude_kp;
    float attitude_ki;
    float integral_limit_dps;
    float accel_trust_min_g;
    float accel_trust_max_g;
    float max_dt_s;
    float dt_tolerance_fraction;
    float external_heading_gain;
    float external_heading_max_correction_dps;
    float external_heading_max_accuracy_deg;
    uint32_t external_heading_timeout_ms;
    float tilt_enter_deg;
    float tilt_exit_deg;
    uint32_t tilt_hold_ms;
    float vibration_highpass_tau_s;
    float vibration_rms_tau_s;
    float vibration_light_g;
    float vibration_medium_g;
    float vibration_strong_g;
    float stationary_gyro_dps;
    float stationary_accel_error_g;
    float stationary_vibration_g;
    uint32_t stationary_hold_ms;
} IMU_MotionConfig;

typedef struct {
    IMU_HeadingSource source;
    float heading_deg;
    float accuracy_deg;
    uint32_t timestamp_ms;
    bool valid;
    bool disturbed;
} IMU_ExternalHeading;

typedef struct {
    bool stationary;
    bool accel_trusted;
    bool external_heading_valid;
    bool external_heading_disturbed;
    bool sample_dropped;
    bool dt_abnormal;
    bool gyro_saturated;
    bool calibration_valid;
    bool temperature_compensated;
    bool bias_tracking_active;
    bool filter_active;
    uint8_t calibration_flags;
    float applied_gyro_bias_dps[3];
    float confidence;
    float yaw_confidence;
    uint32_t dropped_samples_total;
    uint32_t dt_anomaly_count;
    uint32_t gyro_saturation_count;
    uint32_t external_heading_reject_count;
} IMU_MotionHealth;

typedef struct {
    float roll_deg;
    float pitch_deg;
    float yaw_deg;
    float quaternion[4];
    float accel_roll_deg;
    float accel_pitch_deg;
    float accel_norm_g;
    float angular_rate_dps;
    float vibration_instant_g;
    float vibration_rms_g;
    float accel_correction_weight;
    float filtered_accel_g[3];
    float filtered_gyro_dps[3];
    IMU_TiltDirection tilt_direction;
    IMU_VibrationLevel vibration_level;
    bool tilted;
    bool stationary;
    bool accel_correction_active;
    uint32_t timestamp_ms;
    uint32_t sequence;
} IMU_MotionState;

typedef struct IMU_MotionHandle IMU_MotionHandle;
typedef void (*IMU_MotionEventCallback)(IMU_MotionHandle *handle,
                                        IMU_MotionEvent event,
                                        void *user_context);

struct IMU_MotionHandle {
    IMU_MotionConfig config;
    IMU_MotionState state;
    IMU_MotionHealth health;
    IMU_FilterPipeline filter;
    IMU_ExternalHeading external_heading;
    float quaternion[4];
    float gyro_integral[3];
    float accel_lowpass_g[3];
    float vibration_mean_square;
    uint32_t tilt_candidate_ms;
    uint32_t stationary_candidate_ms;
    uint32_t last_input_sequence;
    IMU_MotionEventCallback callback;
    void *callback_context;
    bool attitude_seeded;
    bool driver_sample_update;
    bool initialized;
};

void IMU_MotionDefaultConfig(IMU_MotionConfig *config);
IMU_MotionStatus IMU_MotionInit(IMU_MotionHandle *handle,
                                const IMU_MotionConfig *config);
void IMU_MotionReset(IMU_MotionHandle *handle);
IMU_MotionStatus IMU_MotionUpdate(IMU_MotionHandle *handle,
                                  const float accel_g[3],
                                  const float gyro_dps[3],
                                  float dt_s, uint32_t timestamp_ms);
IMU_MotionStatus IMU_MotionUpdateFromICM42688(
    IMU_MotionHandle *handle, const ICM42688_Data *sample, float dt_s);
IMU_MotionStatus IMU_MotionUpdateSample(
    IMU_MotionHandle *handle, const ICM42688_Data *sample);
void IMU_MotionSetExternalHeading(IMU_MotionHandle *handle,
                                  IMU_HeadingSource source,
                                  float heading_deg, float accuracy_deg,
                                  bool disturbed, uint32_t timestamp_ms);
void IMU_MotionClearExternalHeading(IMU_MotionHandle *handle);
const IMU_MotionState *IMU_MotionGetState(const IMU_MotionHandle *handle);
const IMU_MotionHealth *IMU_MotionGetHealth(const IMU_MotionHandle *handle);
void IMU_MotionSetEventCallback(IMU_MotionHandle *handle,
                                IMU_MotionEventCallback callback,
                                void *user_context);
bool IMU_MotionIsTilted(const IMU_MotionHandle *handle);
bool IMU_MotionIsStationary(const IMU_MotionHandle *handle);
float IMU_MotionGetRoll(const IMU_MotionHandle *handle);
float IMU_MotionGetPitch(const IMU_MotionHandle *handle);
float IMU_MotionGetYaw(const IMU_MotionHandle *handle);
float IMU_MotionGetVibration(const IMU_MotionHandle *handle);

#ifdef __cplusplus
}
#endif
#endif
