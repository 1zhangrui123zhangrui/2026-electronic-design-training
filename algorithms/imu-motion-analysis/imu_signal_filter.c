#include "imu_signal_filter.h"

#include <math.h>
#include <string.h>

#define IMU_FILTER_PI 3.14159265358979323846f
#define IMU_FILTER_SQRT2 1.41421356237309504880f

static float IMU_Median3(float a, float b, float c)
{
    if (a > b) {
        float temporary = a;
        a = b;
        b = temporary;
    }
    if (b > c) {
        float temporary = b;
        b = c;
        c = temporary;
    }
    return a > b ? a : b;
}

static float IMU_BiquadProcess(const IMU_BiquadCoefficients *coefficients,
                               IMU_BiquadState *state, float input)
{
    float output = coefficients->b0 * input +
                   coefficients->b1 * state->x1 +
                   coefficients->b2 * state->x2 -
                   coefficients->a1 * state->y1 -
                   coefficients->a2 * state->y2;
    state->x2 = state->x1;
    state->x1 = input;
    state->y2 = state->y1;
    state->y1 = output;
    return output;
}

static void IMU_DesignLowpass(float sample_rate_hz, float cutoff_hz,
                              IMU_BiquadCoefficients *coefficients)
{
    float k = tanf(IMU_FILTER_PI * cutoff_hz / sample_rate_hz);
    float norm = 1.0f /
        (1.0f + IMU_FILTER_SQRT2 * k + k * k);
    coefficients->b0 = k * k * norm;
    coefficients->b1 = 2.0f * coefficients->b0;
    coefficients->b2 = coefficients->b0;
    coefficients->a1 = 2.0f * (k * k - 1.0f) * norm;
    coefficients->a2 =
        (1.0f - IMU_FILTER_SQRT2 * k + k * k) * norm;
}

static void IMU_DesignNotch(float sample_rate_hz, float frequency_hz,
                            float q, IMU_BiquadCoefficients *coefficients)
{
    float omega = 2.0f * IMU_FILTER_PI * frequency_hz / sample_rate_hz;
    float alpha = sinf(omega) / (2.0f * q);
    float a0 = 1.0f + alpha;
    coefficients->b0 = 1.0f / a0;
    coefficients->b1 = -2.0f * cosf(omega) / a0;
    coefficients->b2 = coefficients->b0;
    coefficients->a1 = coefficients->b1;
    coefficients->a2 = (1.0f - alpha) / a0;
}

static float IMU_ProcessAxis(const IMU_FilterPipeline *pipeline,
                             IMU_AxisFilter *axis, float input)
{
    float value = input;
    if (pipeline->config.median_enabled) {
        axis->median_history[axis->median_index] = input;
        axis->median_index = (uint8_t)((axis->median_index + 1U) % 3U);
        if (axis->median_count < 3U) axis->median_count++;
        if (axis->median_count == 3U) {
            value = IMU_Median3(axis->median_history[0],
                                axis->median_history[1],
                                axis->median_history[2]);
        }
    }
    if (pipeline->config.lowpass_enabled) {
        value = IMU_BiquadProcess(&pipeline->lowpass_coefficients,
                                  &axis->lowpass, value);
    }
    if (pipeline->config.notch_enabled) {
        value = IMU_BiquadProcess(&pipeline->notch_coefficients,
                                  &axis->notch, value);
    }
    return value;
}

void IMU_FilterDefaultConfig(IMU_FilterConfig *config)
{
    if (config == NULL) return;
    config->sample_rate_hz = 200.0f;
    config->median_enabled = true;
    config->lowpass_enabled = true;
    config->lowpass_cutoff_hz = 20.0f;
    config->notch_enabled = false;
    config->notch_frequency_hz = 50.0f;
    config->notch_q = 5.0f;
}

IMU_FilterStatus IMU_FilterInit(IMU_FilterPipeline *pipeline,
                                const IMU_FilterConfig *config)
{
    float nyquist;
    if (pipeline == NULL || config == NULL) return IMU_FILTER_ERROR_NULL;
    nyquist = config->sample_rate_hz * 0.5f;
    if (config->sample_rate_hz <= 0.0f ||
        (config->lowpass_enabled &&
         (config->lowpass_cutoff_hz <= 0.0f ||
          config->lowpass_cutoff_hz >= nyquist)) ||
        (config->notch_enabled &&
         (config->notch_frequency_hz <= 0.0f ||
          config->notch_frequency_hz >= nyquist || config->notch_q <= 0.0f))) {
        return IMU_FILTER_ERROR_PARAM;
    }
    memset(pipeline, 0, sizeof(*pipeline));
    pipeline->config = *config;
    if (config->lowpass_enabled) {
        IMU_DesignLowpass(config->sample_rate_hz,
                          config->lowpass_cutoff_hz,
                          &pipeline->lowpass_coefficients);
    }
    if (config->notch_enabled) {
        IMU_DesignNotch(config->sample_rate_hz,
                        config->notch_frequency_hz, config->notch_q,
                        &pipeline->notch_coefficients);
    }
    pipeline->initialized = true;
    return IMU_FILTER_OK;
}

void IMU_FilterReset(IMU_FilterPipeline *pipeline)
{
    IMU_FilterConfig config;
    if (pipeline == NULL || !pipeline->initialized) return;
    config = pipeline->config;
    (void)IMU_FilterInit(pipeline, &config);
}

IMU_FilterStatus IMU_FilterProcess(IMU_FilterPipeline *pipeline,
                                   const float accel_input[3],
                                   const float gyro_input[3],
                                   float accel_output[3],
                                   float gyro_output[3])
{
    uint32_t axis;
    if (pipeline == NULL || accel_input == NULL || gyro_input == NULL ||
        accel_output == NULL || gyro_output == NULL) {
        return IMU_FILTER_ERROR_NULL;
    }
    if (!pipeline->initialized) return IMU_FILTER_ERROR_PARAM;
    if (pipeline->processed_samples == 0U) {
        for (axis = 0U; axis < 3U; ++axis) {
            uint32_t index;
            for (index = 0U; index < 3U; ++index) {
                pipeline->accel[axis].median_history[index] =
                    accel_input[axis];
                pipeline->gyro[axis].median_history[index] =
                    gyro_input[axis];
            }
            pipeline->accel[axis].median_count = 3U;
            pipeline->gyro[axis].median_count = 3U;
            pipeline->accel[axis].lowpass.x1 = accel_input[axis];
            pipeline->accel[axis].lowpass.x2 = accel_input[axis];
            pipeline->accel[axis].lowpass.y1 = accel_input[axis];
            pipeline->accel[axis].lowpass.y2 = accel_input[axis];
            pipeline->gyro[axis].lowpass.x1 = gyro_input[axis];
            pipeline->gyro[axis].lowpass.x2 = gyro_input[axis];
            pipeline->gyro[axis].lowpass.y1 = gyro_input[axis];
            pipeline->gyro[axis].lowpass.y2 = gyro_input[axis];
            pipeline->accel[axis].notch = pipeline->accel[axis].lowpass;
            pipeline->gyro[axis].notch = pipeline->gyro[axis].lowpass;
            accel_output[axis] = accel_input[axis];
            gyro_output[axis] = gyro_input[axis];
        }
        pipeline->processed_samples++;
        return IMU_FILTER_OK;
    }
    for (axis = 0U; axis < 3U; ++axis) {
        accel_output[axis] = IMU_ProcessAxis(
            pipeline, &pipeline->accel[axis], accel_input[axis]);
        gyro_output[axis] = IMU_ProcessAxis(
            pipeline, &pipeline->gyro[axis], gyro_input[axis]);
    }
    pipeline->processed_samples++;
    return IMU_FILTER_OK;
}
