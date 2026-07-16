#ifndef IMU_SIGNAL_FILTER_H
#define IMU_SIGNAL_FILTER_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    IMU_FILTER_OK = 0,
    IMU_FILTER_ERROR_NULL,
    IMU_FILTER_ERROR_PARAM
} IMU_FilterStatus;

typedef struct {
    float sample_rate_hz;
    bool median_enabled;
    bool lowpass_enabled;
    float lowpass_cutoff_hz;
    bool notch_enabled;
    float notch_frequency_hz;
    float notch_q;
} IMU_FilterConfig;

typedef struct {
    float b0;
    float b1;
    float b2;
    float a1;
    float a2;
} IMU_BiquadCoefficients;

typedef struct {
    float x1;
    float x2;
    float y1;
    float y2;
} IMU_BiquadState;

typedef struct {
    float median_history[3];
    uint8_t median_count;
    uint8_t median_index;
    IMU_BiquadState lowpass;
    IMU_BiquadState notch;
} IMU_AxisFilter;

typedef struct {
    IMU_FilterConfig config;
    IMU_BiquadCoefficients lowpass_coefficients;
    IMU_BiquadCoefficients notch_coefficients;
    IMU_AxisFilter accel[3];
    IMU_AxisFilter gyro[3];
    uint32_t processed_samples;
    bool initialized;
} IMU_FilterPipeline;

void IMU_FilterDefaultConfig(IMU_FilterConfig *config);
IMU_FilterStatus IMU_FilterInit(IMU_FilterPipeline *pipeline,
                                const IMU_FilterConfig *config);
void IMU_FilterReset(IMU_FilterPipeline *pipeline);
IMU_FilterStatus IMU_FilterProcess(IMU_FilterPipeline *pipeline,
                                   const float accel_input[3],
                                   const float gyro_input[3],
                                   float accel_output[3],
                                   float gyro_output[3]);

#ifdef __cplusplus
}
#endif
#endif
