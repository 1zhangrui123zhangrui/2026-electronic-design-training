#include "icm42688.h"

#include <limits.h>
#include <math.h>
#include <stddef.h>
#include <string.h>

#define ICM_DEVICE_CONFIG       0x11U
#define ICM_INT_CONFIG          0x14U
#define ICM_TEMP_DATA1          0x1DU
#define ICM_INT_STATUS          0x2DU
#define ICM_PWR_MGMT0           0x4EU
#define ICM_GYRO_CONFIG0        0x4FU
#define ICM_ACCEL_CONFIG0       0x50U
#define ICM_GYRO_ACCEL_CONFIG0  0x52U
#define ICM_INT_CONFIG1         0x64U
#define ICM_INT_SOURCE0         0x65U
#define ICM_WHO_AM_I            0x75U
#define ICM_REG_BANK_SEL        0x76U
#define ICM_SPI_READ            0x80U
#define ICM_SOFT_RESET          0x01U
#define ICM_SENSOR_LOW_NOISE    0x0FU
#define ICM_DATA_READY_BIT      0x08U
#define ICM_INT1_PUSH_PULL_HIGH 0x03U

#define ICM_DEFAULT_TIMEOUT_MS              5U
#define ICM_DEFAULT_RECOVERY_ERRORS         3U
#define ICM_DEFAULT_RECOVERY_INTERVAL_MS  100U
#define ICM_DEFAULT_CAL_GYRO_DPS             3.0f
#define ICM_DEFAULT_CAL_ACCEL_G              0.15f
#define ICM_GYRO_SATURATION_RAW          32112
#define ICM_MIN_CALIBRATION_SPAN_G            0.5f

static float ICM_Abs(float value)
{
    return value < 0.0f ? -value : value;
}

static bool ICM_ValidOdr(ICM42688_Odr odr)
{
    switch (odr) {
    case ICM42688_ODR_1KHZ:
    case ICM42688_ODR_500HZ:
    case ICM42688_ODR_200HZ:
    case ICM42688_ODR_100HZ:
    case ICM42688_ODR_50HZ:
    case ICM42688_ODR_25HZ:
    case ICM42688_ODR_12_5HZ:
        return true;
    default:
        return false;
    }
}

static uint32_t ICM_OdrPeriodUs(ICM42688_Odr odr)
{
    switch (odr) {
    case ICM42688_ODR_1KHZ: return 1000U;
    case ICM42688_ODR_500HZ: return 2000U;
    case ICM42688_ODR_200HZ: return 5000U;
    case ICM42688_ODR_100HZ: return 10000U;
    case ICM42688_ODR_50HZ: return 20000U;
    case ICM42688_ODR_25HZ: return 40000U;
    case ICM42688_ODR_12_5HZ: return 80000U;
    default: return 5000U;
    }
}

static uint32_t ICM_NowUs(const ICM42688_Handle *handle)
{
    if (handle->config.get_time_us != NULL) {
        return handle->config.get_time_us(handle->config.time_context);
    }
    return HAL_GetTick() * 1000U;
}

static bool ICM_DefaultAxisMap(const ICM42688_Config *config)
{
    return config->axis_map[0] == ICM42688_AXIS_X &&
           config->axis_map[1] == ICM42688_AXIS_X &&
           config->axis_map[2] == ICM42688_AXIS_X &&
           config->axis_sign[0] == 0 && config->axis_sign[1] == 0 &&
           config->axis_sign[2] == 0;
}

static bool ICM_ValidAxisMap(const ICM42688_Config *config)
{
    bool used[3] = {false, false, false};
    uint32_t i;
    for (i = 0U; i < 3U; ++i) {
        uint32_t axis = (uint32_t)config->axis_map[i];
        if (axis > 2U || used[axis] ||
            (config->axis_sign[i] != 1 && config->axis_sign[i] != -1)) {
            return false;
        }
        used[axis] = true;
    }
    return true;
}

static void ICM_SetIdentityMatrix(float matrix[3][3])
{
    uint32_t row;
    uint32_t column;
    for (row = 0U; row < 3U; ++row) {
        for (column = 0U; column < 3U; ++column) {
            matrix[row][column] = row == column ? 1.0f : 0.0f;
        }
    }
}

static void ICM_ApplyMatrix(const float matrix[3][3],
                            const float input[3], float output[3])
{
    uint32_t row;
    for (row = 0U; row < 3U; ++row) {
        output[row] = matrix[row][0] * input[0] +
                      matrix[row][1] * input[1] +
                      matrix[row][2] * input[2];
    }
}

static bool ICM_ValidMatrix(const float matrix[3][3]);

static bool ICM_Invert3x3(const float input[3][3], float output[3][3])
{
    float determinant =
        input[0][0] * (input[1][1] * input[2][2] -
                       input[1][2] * input[2][1]) -
        input[0][1] * (input[1][0] * input[2][2] -
                       input[1][2] * input[2][0]) +
        input[0][2] * (input[1][0] * input[2][1] -
                       input[1][1] * input[2][0]);
    float inverse_determinant;
    if (!isfinite(determinant) || ICM_Abs(determinant) < 0.01f) {
        return false;
    }
    inverse_determinant = 1.0f / determinant;
    output[0][0] = (input[1][1] * input[2][2] -
                    input[1][2] * input[2][1]) * inverse_determinant;
    output[0][1] = (input[0][2] * input[2][1] -
                    input[0][1] * input[2][2]) * inverse_determinant;
    output[0][2] = (input[0][1] * input[1][2] -
                    input[0][2] * input[1][1]) * inverse_determinant;
    output[1][0] = (input[1][2] * input[2][0] -
                    input[1][0] * input[2][2]) * inverse_determinant;
    output[1][1] = (input[0][0] * input[2][2] -
                    input[0][2] * input[2][0]) * inverse_determinant;
    output[1][2] = (input[0][2] * input[1][0] -
                    input[0][0] * input[1][2]) * inverse_determinant;
    output[2][0] = (input[1][0] * input[2][1] -
                    input[1][1] * input[2][0]) * inverse_determinant;
    output[2][1] = (input[0][1] * input[2][0] -
                    input[0][0] * input[2][1]) * inverse_determinant;
    output[2][2] = (input[0][0] * input[1][1] -
                    input[0][1] * input[1][0]) * inverse_determinant;
    return ICM_ValidMatrix((const float (*)[3])output);
}

static uint32_t ICM_Checksum(const uint8_t *data, size_t length)
{
    uint32_t value = 2166136261UL;
    size_t i;
    for (i = 0U; i < length; ++i) {
        value ^= data[i];
        value *= 16777619UL;
    }
    return value;
}

static void ICM_UpdateProfileChecksum(ICM42688_CalibrationData *profile)
{
    profile->checksum = ICM_Checksum(
        (const uint8_t *)profile,
        offsetof(ICM42688_CalibrationData, checksum));
}

static bool ICM_ValidMatrix(const float matrix[3][3])
{
    uint32_t row;
    uint32_t column;
    for (row = 0U; row < 3U; ++row) {
        for (column = 0U; column < 3U; ++column) {
            if (!isfinite(matrix[row][column]) ||
                ICM_Abs(matrix[row][column]) > 10.0f) {
                return false;
            }
        }
        if (ICM_Abs(matrix[row][row]) < 0.1f) return false;
    }
    return true;
}

static void ICM_GetTemperatureBias(const ICM42688_Handle *handle,
                                   float temperature_c, float bias[3],
                                   bool *compensated)
{
    const ICM42688_CalibrationData *profile =
        &handle->calibration_profile;
    uint32_t count = profile->temperature_point_count;
    uint32_t lower;
    uint32_t axis;

    if (count == 0U) {
        for (axis = 0U; axis < 3U; ++axis) {
            bias[axis] = profile->gyro_bias_dps[axis];
        }
        *compensated = false;
        return;
    }
    if (count == 1U ||
        temperature_c <= profile->temperature_points[0].temperature_c) {
        for (axis = 0U; axis < 3U; ++axis) {
            bias[axis] = profile->temperature_points[0].gyro_bias_dps[axis];
        }
        *compensated = true;
        return;
    }
    if (temperature_c >=
        profile->temperature_points[count - 1U].temperature_c) {
        for (axis = 0U; axis < 3U; ++axis) {
            bias[axis] =
                profile->temperature_points[count - 1U].gyro_bias_dps[axis];
        }
        *compensated = true;
        return;
    }

    for (lower = 0U; lower + 1U < count; ++lower) {
        const ICM42688_TemperaturePoint *a =
            &profile->temperature_points[lower];
        const ICM42688_TemperaturePoint *b =
            &profile->temperature_points[lower + 1U];
        if (temperature_c <= b->temperature_c) {
            float ratio = (temperature_c - a->temperature_c) /
                          (b->temperature_c - a->temperature_c);
            for (axis = 0U; axis < 3U; ++axis) {
                bias[axis] = a->gyro_bias_dps[axis] + ratio *
                    (b->gyro_bias_dps[axis] - a->gyro_bias_dps[axis]);
            }
            *compensated = true;
            return;
        }
    }
}

static void ICM_RecordResult(ICM42688_Handle *handle,
                             HAL_StatusTypeDef result)
{
    if (result == HAL_OK) {
        handle->statistics.consecutive_errors = 0U;
        return;
    }

    handle->statistics.spi_errors++;
    handle->statistics.last_hal_error = HAL_SPI_GetError(handle->config.spi);
    if (handle->statistics.consecutive_errors < UINT8_MAX) {
        handle->statistics.consecutive_errors++;
    }
    if (handle->config.auto_recover &&
        handle->statistics.consecutive_errors >=
            handle->config.max_consecutive_errors) {
        handle->recovery_pending = true;
    }
}

static void ICM_Select(ICM42688_Handle *handle, GPIO_PinState state)
{
    HAL_GPIO_WritePin(handle->config.cs_port, handle->config.cs_pin, state);
}

static ICM42688_Status ICM_Transfer(ICM42688_Handle *handle, uint8_t reg,
                                    uint8_t *data, uint16_t length, bool read)
{
    HAL_StatusTypeDef result;
    uint8_t address;

    if (handle == NULL || data == NULL) return ICM42688_ERROR_NULL;
    if (handle->config.spi == NULL || length == 0U) {
        return ICM42688_ERROR_PARAM;
    }

    address = read ? (uint8_t)(reg | ICM_SPI_READ) : reg;
    ICM_Select(handle, GPIO_PIN_RESET);
    result = HAL_SPI_Transmit(handle->config.spi, &address, 1U,
                              handle->config.timeout_ms);
    if (result == HAL_OK) {
        result = read
                     ? HAL_SPI_Receive(handle->config.spi, data, length,
                                       handle->config.timeout_ms)
                     : HAL_SPI_Transmit(handle->config.spi, data, length,
                                        handle->config.timeout_ms);
    }
    ICM_Select(handle, GPIO_PIN_SET);
    ICM_RecordResult(handle, result);
    handle->last_status = result == HAL_OK ? ICM42688_OK : ICM42688_ERROR_HAL;
    return handle->last_status;
}

static ICM42688_Status ICM_WriteChecked(ICM42688_Handle *handle,
                                        uint8_t reg, uint8_t value,
                                        uint8_t mask)
{
    uint8_t readback;
    ICM42688_Status status = ICM42688_WriteRegister(handle, reg, value);
    if (status != ICM42688_OK) return status;
    status = ICM42688_ReadRegister(handle, reg, &readback);
    if (status != ICM42688_OK) return status;
    if ((readback & mask) != (value & mask)) {
        handle->statistics.register_verify_failures++;
        handle->last_status = ICM42688_ERROR_VERIFY;
        return ICM42688_ERROR_VERIFY;
    }
    return ICM42688_OK;
}

static ICM42688_Status ICM_Configure(ICM42688_Handle *handle, bool reset)
{
    uint8_t id;
    uint8_t gyro_config;
    uint8_t accel_config;
    uint8_t filter_config;
    ICM42688_Status status;

    ICM_Select(handle, GPIO_PIN_SET);
    HAL_Delay(2U);
    if (reset) {
        status = ICM42688_WriteRegister(handle, ICM_DEVICE_CONFIG,
                                        ICM_SOFT_RESET);
        if (status != ICM42688_OK) return status;
        HAL_Delay(2U);
    }

    status = ICM42688_WriteRegister(handle, ICM_REG_BANK_SEL, 0x00U);
    if (status != ICM42688_OK) return status;
    status = ICM42688_GetWhoAmI(handle, &id);
    if (status != ICM42688_OK) return status;
    if (id != ICM42688_WHO_AM_I_VALUE) {
        handle->last_status = ICM42688_ERROR_ID;
        return ICM42688_ERROR_ID;
    }

    gyro_config = (uint8_t)(((uint8_t)handle->config.gyro_range << 5U) |
                            (uint8_t)handle->config.odr);
    accel_config = (uint8_t)(((uint8_t)handle->config.accel_range << 5U) |
                             (uint8_t)handle->config.odr);
    filter_config =
        (uint8_t)(((uint8_t)handle->config.accel_filter << 4U) |
                  (uint8_t)handle->config.gyro_filter);

    status = ICM_WriteChecked(handle, ICM_GYRO_CONFIG0, gyro_config, 0xEFU);
    if (status != ICM42688_OK) return status;
    status = ICM_WriteChecked(handle, ICM_ACCEL_CONFIG0, accel_config, 0xEFU);
    if (status != ICM42688_OK) return status;
    status = ICM_WriteChecked(handle, ICM_GYRO_ACCEL_CONFIG0,
                              filter_config, 0x77U);
    if (status != ICM42688_OK) return status;
    status = ICM_WriteChecked(handle, ICM_PWR_MGMT0,
                              ICM_SENSOR_LOW_NOISE, 0x0FU);
    if (status != ICM42688_OK) return status;

    if (handle->config.use_data_ready_interrupt) {
        uint8_t int_config1;
        status = ICM_WriteChecked(handle, ICM_INT_CONFIG,
                                  ICM_INT1_PUSH_PULL_HIGH, 0x07U);
        if (status != ICM42688_OK) return status;
        status = ICM42688_ReadRegister(handle, ICM_INT_CONFIG1,
                                       &int_config1);
        if (status != ICM42688_OK) return status;
        int_config1 &= (uint8_t)~0x10U;
        status = ICM_WriteChecked(handle, ICM_INT_CONFIG1,
                                  int_config1, 0x10U);
        if (status != ICM42688_OK) return status;
        status = ICM_WriteChecked(handle, ICM_INT_SOURCE0,
                                  ICM_DATA_READY_BIT, ICM_DATA_READY_BIT);
        if (status != ICM42688_OK) return status;
    }

    HAL_Delay(50U);
    handle->pending_data_ready = 0U;
    handle->recovery_pending = false;
    handle->statistics.consecutive_errors = 0U;
    handle->last_status = ICM42688_OK;
    return ICM42688_OK;
}

static int16_t ICM_MapRaw(int16_t value, int8_t sign)
{
    int32_t mapped = (int32_t)value * (int32_t)sign;
    if (mapped > INT16_MAX) mapped = INT16_MAX;
    if (mapped < INT16_MIN) mapped = INT16_MIN;
    return (int16_t)mapped;
}

static void ICM_ResetStationaryWindow(ICM42688_StationaryState *state,
                                      uint32_t start_us)
{
    uint32_t axis;
    state->sample_count = 0U;
    state->window_dropped_samples = 0U;
    state->window_start_us = start_us;
    for (axis = 0U; axis < 3U; ++axis) {
        state->gyro_sum[axis] = 0.0;
        state->accel_sum[axis] = 0.0;
        state->gyro_sum_square[axis] = 0.0;
        state->accel_sum_square[axis] = 0.0;
    }
}

static void ICM_UpdateStationaryState(ICM42688_Handle *handle,
                                      const ICM42688_Data *data)
{
    ICM42688_StationaryState *state = &handle->stationary_state;
    const ICM42688_StationaryConfig *config = &handle->config.stationary;
    uint32_t window_us = config->window_ms * 1000U;
    uint32_t axis;

    if (state->sample_count == 0U) state->window_start_us = data->timestamp_us;
    for (axis = 0U; axis < 3U; ++axis) {
        float gyro = data->gyro_dps[axis];
        float accel = data->accel_g[axis];
        state->gyro_sum[axis] += gyro;
        state->accel_sum[axis] += accel;
        state->gyro_sum_square[axis] += gyro * gyro;
        state->accel_sum_square[axis] += accel * accel;
    }
    state->sample_count++;
    state->window_dropped_samples += data->dropped_samples;

    if ((uint32_t)(data->timestamp_us - state->window_start_us) < window_us) {
        return;
    }

    {
        uint32_t expected_samples = window_us / handle->expected_period_us;
        uint32_t minimum_samples = expected_samples / 2U;
        bool valid = state->sample_count >= minimum_samples &&
                     state->sample_count >= 4U &&
                     state->window_dropped_samples == 0U;
        float gyro_norm_squared = 0.0f;
        float accel_norm_squared = 0.0f;

        for (axis = 0U; axis < 3U; ++axis) {
            float count = (float)state->sample_count;
            float gyro_mean = state->gyro_sum[axis] / count;
            float accel_mean = state->accel_sum[axis] / count;
            float gyro_variance =
                state->gyro_sum_square[axis] / count - gyro_mean * gyro_mean;
            float accel_variance =
                state->accel_sum_square[axis] / count - accel_mean * accel_mean;
            if (gyro_variance < 0.0f) gyro_variance = 0.0f;
            if (accel_variance < 0.0f) accel_variance = 0.0f;
            state->gyro_mean_dps[axis] = gyro_mean;
            state->accel_mean_g[axis] = accel_mean;
            state->gyro_variance_dps2[axis] = gyro_variance;
            state->accel_variance_g2[axis] = accel_variance;
            gyro_norm_squared += gyro_mean * gyro_mean;
            accel_norm_squared += accel_mean * accel_mean;
            if (gyro_variance > config->max_gyro_variance_dps2 ||
                accel_variance > config->max_accel_variance_g2) {
                valid = false;
            }
        }
        state->gyro_mean_norm_dps = sqrtf(gyro_norm_squared);
        state->accel_mean_norm_g = sqrtf(accel_norm_squared);
        if (state->gyro_mean_norm_dps > config->max_gyro_mean_dps ||
            ICM_Abs(state->accel_mean_norm_g - 1.0f) >
                config->accel_norm_tolerance_g) {
            valid = false;
        }

        state->current_window_valid = valid;
        if (valid) {
            if (state->consecutive_valid_windows < UINT8_MAX) {
                state->consecutive_valid_windows++;
            }
        } else {
            state->consecutive_valid_windows = 0U;
        }
        state->stationary =
            state->consecutive_valid_windows >=
            config->required_consecutive_windows;
        handle->statistics.stationary_windows++;
    }
    ICM_ResetStationaryWindow(state, data->timestamp_us);
}

static void ICM_UpdateRuntimeBias(ICM42688_Handle *handle,
                                  const ICM42688_Data *data,
                                  const float temperature_bias[3])
{
    uint32_t axis;
    float alpha;
    if (!handle->config.enable_runtime_bias_tracking ||
        !handle->stationary_state.stationary ||
        handle->calibration.active) {
        return;
    }
    alpha = handle->config.runtime_bias_learning_rate;
    for (axis = 0U; axis < 3U; ++axis) {
        float residual = data->gyro_uncalibrated_dps[axis] -
                         temperature_bias[axis];
        handle->runtime_bias_correction_dps[axis] +=
            alpha * (residual - handle->runtime_bias_correction_dps[axis]);
    }
    handle->statistics.runtime_bias_updates++;
}

static ICM42688_Status ICM_ReadSample(ICM42688_Handle *handle,
                                      ICM42688_Data *data,
                                      uint32_t timestamp_us,
                                      uint16_t dropped_samples)
{
    uint8_t bytes[14];
    int16_t sensor_accel[3];
    int16_t sensor_gyro[3];
    int16_t temperature;
    float accel_input[3];
    float gyro_input[3];
    float gyro_zeroed[3];
    float temperature_bias[3];
    bool temperature_compensated;
    uint32_t i;
    ICM42688_Status status;

    status = ICM_Transfer(handle, ICM_TEMP_DATA1, bytes, sizeof(bytes), true);
    if (status != ICM42688_OK) return status;

    temperature = (int16_t)(((uint16_t)bytes[0] << 8U) | bytes[1]);
    data->temperature_c = (float)temperature / 132.48f + 25.0f;
    for (i = 0U; i < 3U; ++i) {
        sensor_accel[i] =
            (int16_t)(((uint16_t)bytes[2U + i * 2U] << 8U) |
                      bytes[3U + i * 2U]);
        sensor_gyro[i] =
            (int16_t)(((uint16_t)bytes[8U + i * 2U] << 8U) |
                      bytes[9U + i * 2U]);
    }

    data->gyro_saturated = false;
    for (i = 0U; i < 3U; ++i) {
        uint32_t source = (uint32_t)handle->config.axis_map[i];
        int8_t sign = handle->config.axis_sign[i];
        data->accel_raw[i] = ICM_MapRaw(sensor_accel[source], sign);
        data->gyro_raw[i] = ICM_MapRaw(sensor_gyro[source], sign);
        data->accel_uncalibrated_g[i] =
            ((float)sensor_accel[source] * (float)sign) /
            handle->accel_lsb_per_g;
        data->gyro_uncalibrated_dps[i] =
            ((float)sensor_gyro[source] * (float)sign) /
            handle->gyro_lsb_per_dps;
        accel_input[i] = data->accel_uncalibrated_g[i] -
                         handle->calibration_profile.accel_bias_g[i];
        if (data->gyro_raw[i] >= ICM_GYRO_SATURATION_RAW ||
            data->gyro_raw[i] <= -ICM_GYRO_SATURATION_RAW) {
            data->gyro_saturated = true;
        }
    }

    ICM_GetTemperatureBias(handle, data->temperature_c, temperature_bias,
                           &temperature_compensated);
    for (i = 0U; i < 3U; ++i) {
        gyro_input[i] = data->gyro_uncalibrated_dps[i];
        data->applied_gyro_bias_dps[i] = temperature_bias[i] +
            handle->runtime_bias_correction_dps[i];
        gyro_zeroed[i] = gyro_input[i] - temperature_bias[i] -
                         handle->runtime_bias_correction_dps[i];
    }
    ICM_ApplyMatrix((const float (*)[3])
                        handle->calibration_profile.accel_matrix,
                    accel_input, data->accel_g);
    ICM_ApplyMatrix((const float (*)[3])
                        handle->calibration_profile.gyro_matrix,
                    gyro_zeroed, data->gyro_dps);

    data->timestamp_us = timestamp_us;
    data->timestamp_ms = HAL_GetTick();
    data->dropped_samples = dropped_samples;
    data->calibration_flags = handle->calibration_profile.flags;
    data->temperature_compensated = temperature_compensated;
    data->calibration_valid =
        (handle->calibration_profile.flags &
         ICM42688_CAL_FLAG_GYRO_BIAS) != 0U;
    data->runtime_bias_tracking =
        handle->config.enable_runtime_bias_tracking &&
        handle->stationary_state.stationary;

    if (handle->last_sample_timestamp_us == 0U) {
        data->dt_s = (float)handle->expected_period_us * 0.000001f;
    } else {
        uint32_t elapsed = timestamp_us - handle->last_sample_timestamp_us;
        uint32_t estimated_samples =
            (elapsed + handle->expected_period_us / 2U) /
            handle->expected_period_us;
        uint32_t expected_elapsed;
        if (estimated_samples == 0U) estimated_samples = 1U;
        if (dropped_samples == 0U && estimated_samples > 1U) {
            uint32_t inferred = estimated_samples - 1U;
            data->dropped_samples = inferred > UINT16_MAX
                                        ? UINT16_MAX
                                        : (uint16_t)inferred;
        }
        expected_elapsed = (uint32_t)(data->dropped_samples + 1U) *
                           handle->expected_period_us;
        data->dt_s = (float)elapsed * 0.000001f;
        if (elapsed < expected_elapsed / 2U ||
            elapsed > expected_elapsed + expected_elapsed / 2U) {
            handle->statistics.dt_anomalies++;
        }
    }
    handle->last_sample_timestamp_us = timestamp_us;
    handle->sample_sequence++;
    data->sequence = handle->sample_sequence;
    handle->statistics.samples++;
    handle->statistics.dropped_samples += data->dropped_samples;
    if (data->gyro_saturated) handle->statistics.gyro_saturations++;

    ICM_UpdateStationaryState(handle, data);
    data->stationary = handle->stationary_state.stationary;
    ICM_UpdateRuntimeBias(handle, data, temperature_bias);
    handle->last_status = ICM42688_OK;
    return ICM42688_OK;
}

void ICM42688_DefaultConfig(ICM42688_Config *config,
                            SPI_HandleTypeDef *spi,
                            GPIO_TypeDef *cs_port,
                            uint16_t cs_pin)
{
    if (config == NULL) return;
    memset(config, 0, sizeof(*config));
    config->spi = spi;
    config->cs_port = cs_port;
    config->cs_pin = cs_pin;
    config->timeout_ms = ICM_DEFAULT_TIMEOUT_MS;
    config->gyro_range = ICM42688_GYRO_500DPS;
    config->accel_range = ICM42688_ACCEL_4G;
    config->odr = ICM42688_ODR_200HZ;
    config->gyro_filter = ICM42688_FILTER_ODR_DIV_10;
    config->accel_filter = ICM42688_FILTER_ODR_DIV_10;
    config->axis_map[0] = ICM42688_AXIS_X;
    config->axis_map[1] = ICM42688_AXIS_Y;
    config->axis_map[2] = ICM42688_AXIS_Z;
    config->axis_sign[0] = 1;
    config->axis_sign[1] = 1;
    config->axis_sign[2] = 1;
    config->auto_recover = true;
    config->max_consecutive_errors = ICM_DEFAULT_RECOVERY_ERRORS;
    config->recovery_interval_ms = ICM_DEFAULT_RECOVERY_INTERVAL_MS;
    config->stationary.window_ms = 300U;
    config->stationary.required_consecutive_windows = 2U;
    config->stationary.max_gyro_mean_dps = 0.4f;
    config->stationary.accel_norm_tolerance_g = 0.08f;
    config->stationary.max_gyro_variance_dps2 = 0.05f;
    config->stationary.max_accel_variance_g2 = 0.0004f;
    config->enable_runtime_bias_tracking = true;
    config->runtime_bias_learning_rate = 0.001f;
}

void ICM42688_ResetCalibration(ICM42688_Handle *handle)
{
    ICM42688_CalibrationData *profile;
    if (handle == NULL) return;
    profile = &handle->calibration_profile;
    memset(profile, 0, sizeof(*profile));
    profile->magic = ICM42688_CALIBRATION_MAGIC;
    profile->version = ICM42688_CALIBRATION_VERSION;
    profile->data_size = (uint16_t)sizeof(*profile);
    profile->gyro_range = (uint8_t)handle->config.gyro_range;
    profile->accel_range = (uint8_t)handle->config.accel_range;
    ICM_SetIdentityMatrix(profile->gyro_matrix);
    ICM_SetIdentityMatrix(profile->accel_matrix);
    memset(handle->gyro_bias_dps, 0, sizeof(handle->gyro_bias_dps));
    memset(handle->runtime_bias_correction_dps, 0,
           sizeof(handle->runtime_bias_correction_dps));
    ICM_UpdateProfileChecksum(profile);
}

ICM42688_Status ICM42688_Init(ICM42688_Handle *handle,
                              const ICM42688_Config *config)
{
    static const float gyro_scale[] = {
        16.4f, 32.8f, 65.5f, 131.0f,
        262.0f, 524.3f, 1048.6f, 2097.2f};
    static const float accel_scale[] = {
        2048.0f, 4096.0f, 8192.0f, 16384.0f};
    ICM42688_Config normalized;
    ICM42688_Status status;

    if (handle == NULL || config == NULL) return ICM42688_ERROR_NULL;
    normalized = *config;
    if (normalized.timeout_ms == 0U) {
        normalized.timeout_ms = ICM_DEFAULT_TIMEOUT_MS;
    }
    if (!ICM_ValidOdr(normalized.odr)) {
        normalized.odr = ICM42688_ODR_200HZ;
    }
    if (ICM_DefaultAxisMap(&normalized)) {
        normalized.axis_map[0] = ICM42688_AXIS_X;
        normalized.axis_map[1] = ICM42688_AXIS_Y;
        normalized.axis_map[2] = ICM42688_AXIS_Z;
        normalized.axis_sign[0] = 1;
        normalized.axis_sign[1] = 1;
        normalized.axis_sign[2] = 1;
    }
    if (normalized.max_consecutive_errors == 0U) {
        normalized.max_consecutive_errors = ICM_DEFAULT_RECOVERY_ERRORS;
    }
    if (normalized.recovery_interval_ms == 0U) {
        normalized.recovery_interval_ms = ICM_DEFAULT_RECOVERY_INTERVAL_MS;
    }
    if (normalized.stationary.window_ms == 0U) {
        normalized.stationary.window_ms = 300U;
        normalized.stationary.required_consecutive_windows = 2U;
        normalized.stationary.max_gyro_mean_dps = 0.4f;
        normalized.stationary.accel_norm_tolerance_g = 0.08f;
        normalized.stationary.max_gyro_variance_dps2 = 0.05f;
        normalized.stationary.max_accel_variance_g2 = 0.0004f;
    }
    if (normalized.runtime_bias_learning_rate == 0.0f) {
        normalized.runtime_bias_learning_rate = 0.001f;
    }

    if (normalized.spi == NULL || normalized.spi->Instance == NULL ||
        normalized.cs_port == NULL || normalized.cs_pin == 0U ||
        normalized.gyro_range > ICM42688_GYRO_15_625DPS ||
        normalized.accel_range > ICM42688_ACCEL_2G ||
        normalized.gyro_filter > ICM42688_FILTER_ODR_DIV_40 ||
        normalized.accel_filter > ICM42688_FILTER_ODR_DIV_40 ||
        !ICM_ValidAxisMap(&normalized) ||
        (normalized.use_data_ready_interrupt &&
         normalized.data_ready_pin == 0U) ||
        normalized.stationary.required_consecutive_windows == 0U ||
        normalized.stationary.max_gyro_mean_dps <= 0.0f ||
        normalized.stationary.accel_norm_tolerance_g <= 0.0f ||
        normalized.stationary.max_gyro_variance_dps2 <= 0.0f ||
        normalized.stationary.max_accel_variance_g2 <= 0.0f ||
        normalized.runtime_bias_learning_rate < 0.0f ||
        normalized.runtime_bias_learning_rate > 1.0f) {
        return ICM42688_ERROR_PARAM;
    }

    memset(handle, 0, sizeof(*handle));
    handle->config = normalized;
    handle->gyro_lsb_per_dps = gyro_scale[normalized.gyro_range];
    handle->accel_lsb_per_g = accel_scale[normalized.accel_range];
    handle->expected_period_us = ICM_OdrPeriodUs(normalized.odr);
    ICM42688_ResetCalibration(handle);
    ICM_ResetStationaryWindow(&handle->stationary_state, 0U);
    status = ICM_Configure(handle, true);
    if (status != ICM42688_OK) return status;
    handle->initialized = true;
    return ICM42688_OK;
}

ICM42688_Status ICM42688_DeInit(ICM42688_Handle *handle)
{
    ICM42688_Status status;
    if (handle == NULL) return ICM42688_ERROR_NULL;
    if (!handle->initialized) return ICM42688_ERROR_PARAM;
    status = ICM42688_WriteRegister(handle, ICM_PWR_MGMT0, 0x00U);
    handle->initialized = false;
    handle->pending_data_ready = 0U;
    handle->calibration.active = false;
    return status;
}

ICM42688_Status ICM42688_ReadRegister(ICM42688_Handle *handle,
                                      uint8_t reg, uint8_t *value)
{
    ICM42688_Status status;
    if (handle == NULL || value == NULL) return ICM42688_ERROR_NULL;
    status = ICM_Transfer(handle, reg, value, 1U, true);
    if (status == ICM42688_OK) handle->statistics.register_reads++;
    return status;
}

ICM42688_Status ICM42688_WriteRegister(ICM42688_Handle *handle,
                                       uint8_t reg, uint8_t value)
{
    ICM42688_Status status;
    if (handle == NULL) return ICM42688_ERROR_NULL;
    status = ICM_Transfer(handle, reg, &value, 1U, false);
    if (status == ICM42688_OK) handle->statistics.register_writes++;
    return status;
}

ICM42688_Status ICM42688_GetWhoAmI(ICM42688_Handle *handle, uint8_t *value)
{
    if (handle == NULL || value == NULL) return ICM42688_ERROR_NULL;
    return ICM42688_ReadRegister(handle, ICM_WHO_AM_I, value);
}

ICM42688_Status ICM42688_Read(ICM42688_Handle *handle, ICM42688_Data *data)
{
    uint32_t timestamp_us;
    if (handle == NULL || data == NULL) return ICM42688_ERROR_NULL;
    if (!handle->initialized) return ICM42688_ERROR_PARAM;
    timestamp_us = ICM_NowUs(handle);
    return ICM_ReadSample(handle, data, timestamp_us, 0U);
}

ICM42688_Status ICM42688_ReadIfReady(ICM42688_Handle *handle,
                                     ICM42688_Data *data)
{
    uint32_t timestamp_us;
    uint32_t pending = 1U;
    uint16_t dropped = 0U;
    uint8_t status_reg;
    ICM42688_Status status;
    if (handle == NULL || data == NULL) return ICM42688_ERROR_NULL;
    if (!handle->initialized) return ICM42688_ERROR_PARAM;

    if (handle->config.use_data_ready_interrupt) {
        uint32_t primask = __get_PRIMASK();
        __disable_irq();
        pending = handle->pending_data_ready;
        timestamp_us = handle->latest_data_ready_us;
        handle->pending_data_ready = 0U;
        if (primask == 0U) __enable_irq();
        if (pending == 0U) {
            handle->statistics.not_ready_reads++;
            return ICM42688_ERROR_NOT_READY;
        }
        if (pending > 1U) {
            uint32_t missed = pending - 1U;
            dropped = missed > UINT16_MAX ? UINT16_MAX : (uint16_t)missed;
        }
    } else {
        status = ICM42688_ReadRegister(handle, ICM_INT_STATUS, &status_reg);
        if (status != ICM42688_OK) return status;
        if ((status_reg & ICM_DATA_READY_BIT) == 0U) {
            handle->statistics.not_ready_reads++;
            return ICM42688_ERROR_NOT_READY;
        }
        timestamp_us = ICM_NowUs(handle);
    }
    return ICM_ReadSample(handle, data, timestamp_us, dropped);
}

void ICM42688_EXTICallback(ICM42688_Handle *handle, uint16_t gpio_pin)
{
    if (handle == NULL || !handle->initialized ||
        !handle->config.use_data_ready_interrupt ||
        gpio_pin != handle->config.data_ready_pin) {
        return;
    }
    handle->latest_data_ready_us = ICM_NowUs(handle);
    if (handle->pending_data_ready < UINT32_MAX) {
        handle->pending_data_ready++;
    }
    handle->statistics.data_ready_events++;
}

bool ICM42688_IsDataReady(const ICM42688_Handle *handle)
{
    if (handle == NULL || !handle->initialized) return false;
    return !handle->config.use_data_ready_interrupt ||
           handle->pending_data_ready > 0U;
}

uint32_t ICM42688_GetExpectedPeriodUs(const ICM42688_Handle *handle)
{
    return handle == NULL ? 0U : handle->expected_period_us;
}

ICM42688_Status ICM42688_Recover(ICM42688_Handle *handle)
{
    ICM42688_Status status;
    if (handle == NULL) return ICM42688_ERROR_NULL;
    if (!handle->initialized) return ICM42688_ERROR_PARAM;
    status = ICM_Configure(handle, true);
    if (status == ICM42688_OK) {
        handle->statistics.recoveries++;
        handle->last_recovery_ms = HAL_GetTick();
        handle->last_sample_timestamp_us = 0U;
    }
    return status;
}

ICM42688_Status ICM42688_Process(ICM42688_Handle *handle, uint32_t now_ms)
{
    if (handle == NULL) return ICM42688_ERROR_NULL;
    if (!handle->initialized) return ICM42688_ERROR_PARAM;
    if (handle->recovery_pending &&
        (uint32_t)(now_ms - handle->last_recovery_ms) >=
            handle->config.recovery_interval_ms) {
        return ICM42688_Recover(handle);
    }
    if (handle->calibration.active) {
        return ICM42688_CalibrationProcess(handle, now_ms);
    }
    return ICM42688_OK;
}

bool ICM42688_IsStationary(const ICM42688_Data *data,
                           float max_gyro_dps,
                           float accel_tolerance_g)
{
    float accel_squared;
    float gyro_squared;
    float lower;
    float upper;
    if (data == NULL || max_gyro_dps <= 0.0f ||
        accel_tolerance_g <= 0.0f || accel_tolerance_g >= 1.0f) {
        return false;
    }
    gyro_squared = data->gyro_dps[0] * data->gyro_dps[0] +
                   data->gyro_dps[1] * data->gyro_dps[1] +
                   data->gyro_dps[2] * data->gyro_dps[2];
    if (gyro_squared > max_gyro_dps * max_gyro_dps) return false;
    accel_squared = data->accel_g[0] * data->accel_g[0] +
                    data->accel_g[1] * data->accel_g[1] +
                    data->accel_g[2] * data->accel_g[2];
    lower = 1.0f - accel_tolerance_g;
    upper = 1.0f + accel_tolerance_g;
    return accel_squared >= lower * lower && accel_squared <= upper * upper;
}

const ICM42688_StationaryState *ICM42688_GetStationaryState(
    const ICM42688_Handle *handle)
{
    return handle == NULL ? NULL : &handle->stationary_state;
}

ICM42688_Status ICM42688_StartGyroCalibration(
    ICM42688_Handle *handle, uint16_t sample_count,
    uint32_t sample_interval_ms, float max_gyro_dps,
    float accel_tolerance_g)
{
    uint32_t i;
    if (handle == NULL) return ICM42688_ERROR_NULL;
    if (!handle->initialized || sample_count == 0U || max_gyro_dps <= 0.0f ||
        accel_tolerance_g <= 0.0f || accel_tolerance_g >= 1.0f) {
        return ICM42688_ERROR_PARAM;
    }
    if (handle->calibration.active) return ICM42688_BUSY;

    memset(&handle->calibration, 0, sizeof(handle->calibration));
    memset(&handle->stationary_state, 0, sizeof(handle->stationary_state));
    handle->calibration.active = true;
    handle->calibration.target_samples = sample_count;
    handle->calibration.max_rejected_samples =
        (uint16_t)(sample_count / 2U + 10U);
    handle->calibration.interval_ms = sample_interval_ms;
    handle->calibration.max_gyro_dps = max_gyro_dps;
    handle->calibration.accel_tolerance_g = accel_tolerance_g;
    handle->calibration.last_sample_ms = HAL_GetTick() - sample_interval_ms;
    handle->calibration.stationary_windows_at_start =
        handle->statistics.stationary_windows;
    for (i = 0U; i < 3U; ++i) {
        handle->calibration.previous_bias_dps[i] =
            handle->calibration_profile.gyro_bias_dps[i];
        handle->calibration_profile.gyro_bias_dps[i] = 0.0f;
        handle->gyro_bias_dps[i] = 0.0f;
        handle->runtime_bias_correction_dps[i] = 0.0f;
    }
    return ICM42688_OK;
}

ICM42688_Status ICM42688_CalibrationProcess(ICM42688_Handle *handle,
                                            uint32_t now_ms)
{
    ICM42688_Data data;
    ICM42688_Status status;
    uint32_t i;
    if (handle == NULL) return ICM42688_ERROR_NULL;
    if (!handle->calibration.active) return ICM42688_ERROR_CALIBRATION;
    if ((uint32_t)(now_ms - handle->calibration.last_sample_ms) <
        handle->calibration.interval_ms) {
        return ICM42688_BUSY;
    }
    handle->calibration.last_sample_ms = now_ms;
    status = ICM42688_Read(handle, &data);
    if (status != ICM42688_OK) return status;

    /*
     * Initial gyro calibration must not depend on the runtime stationary
     * detector. That detector uses the pre-calibration gyro bias and can
     * therefore reject a perfectly still sensor before the bias is known.
     * Use the calibration-specific instantaneous limits instead.
     */
    if (!ICM42688_IsStationary(&data, handle->calibration.max_gyro_dps,
                               handle->calibration.accel_tolerance_g)) {
        handle->calibration.rejected_samples++;
        if (handle->calibration.rejected_samples >
            handle->calibration.max_rejected_samples) {
            for (i = 0U; i < 3U; ++i) {
                handle->calibration_profile.gyro_bias_dps[i] =
                    handle->calibration.previous_bias_dps[i];
                handle->gyro_bias_dps[i] =
                    handle->calibration.previous_bias_dps[i];
            }
            handle->calibration.active = false;
            handle->statistics.calibration_failures++;
            handle->last_status = ICM42688_ERROR_MOTION;
            return ICM42688_ERROR_MOTION;
        }
        return ICM42688_BUSY;
    }

    for (i = 0U; i < 3U; ++i) {
        handle->calibration.sum_dps[i] += data.gyro_uncalibrated_dps[i];
    }
    handle->calibration.accepted_samples++;
    if (handle->calibration.accepted_samples <
        handle->calibration.target_samples) {
        return ICM42688_BUSY;
    }

    ICM42688_SetGyroBias(
        handle,
        handle->calibration.sum_dps[0] /
            (float)handle->calibration.accepted_samples,
        handle->calibration.sum_dps[1] /
            (float)handle->calibration.accepted_samples,
        handle->calibration.sum_dps[2] /
            (float)handle->calibration.accepted_samples);
    handle->calibration.active = false;
    handle->statistics.calibration_successes++;
    handle->last_status = ICM42688_OK;
    return ICM42688_OK;
}

void ICM42688_CancelCalibration(ICM42688_Handle *handle)
{
    uint32_t i;
    if (handle == NULL || !handle->calibration.active) return;
    for (i = 0U; i < 3U; ++i) {
        handle->calibration_profile.gyro_bias_dps[i] =
            handle->calibration.previous_bias_dps[i];
        handle->gyro_bias_dps[i] =
            handle->calibration.previous_bias_dps[i];
    }
    handle->calibration.active = false;
}

bool ICM42688_IsCalibrationBusy(const ICM42688_Handle *handle)
{
    return handle != NULL && handle->calibration.active;
}

ICM42688_Status ICM42688_CalibrateGyro(ICM42688_Handle *handle,
                                       uint16_t sample_count,
                                       uint32_t sample_interval_ms)
{
    ICM42688_Status status = ICM42688_StartGyroCalibration(
        handle, sample_count, sample_interval_ms,
        ICM_DEFAULT_CAL_GYRO_DPS, ICM_DEFAULT_CAL_ACCEL_G);
    if (status != ICM42688_OK) return status;
    do {
        status = ICM42688_CalibrationProcess(handle, HAL_GetTick());
        if (status == ICM42688_BUSY) HAL_Delay(1U);
    } while (status == ICM42688_BUSY);
    return status;
}

void ICM42688_SetGyroBias(ICM42688_Handle *handle,
                          float x, float y, float z)
{
    if (handle == NULL) return;
    handle->gyro_bias_dps[0] = x;
    handle->gyro_bias_dps[1] = y;
    handle->gyro_bias_dps[2] = z;
    handle->calibration_profile.gyro_bias_dps[0] = x;
    handle->calibration_profile.gyro_bias_dps[1] = y;
    handle->calibration_profile.gyro_bias_dps[2] = z;
    handle->calibration_profile.flags |= ICM42688_CAL_FLAG_GYRO_BIAS;
    memset(handle->runtime_bias_correction_dps, 0,
           sizeof(handle->runtime_bias_correction_dps));
    ICM_UpdateProfileChecksum(&handle->calibration_profile);
}

void ICM42688_GetGyroBias(const ICM42688_Handle *handle, float bias_dps[3])
{
    if (handle == NULL || bias_dps == NULL) return;
    bias_dps[0] = handle->gyro_bias_dps[0];
    bias_dps[1] = handle->gyro_bias_dps[1];
    bias_dps[2] = handle->gyro_bias_dps[2];
}

ICM42688_Status ICM42688_SetCalibrationMatrices(
    ICM42688_Handle *handle, const float gyro_matrix[3][3],
    const float accel_bias_g[3], const float accel_matrix[3][3])
{
    uint32_t axis;
    if (handle == NULL || gyro_matrix == NULL || accel_bias_g == NULL ||
        accel_matrix == NULL) {
        return ICM42688_ERROR_NULL;
    }
    if (!ICM_ValidMatrix(gyro_matrix) || !ICM_ValidMatrix(accel_matrix)) {
        return ICM42688_ERROR_CALIBRATION;
    }
    for (axis = 0U; axis < 3U; ++axis) {
        if (!isfinite(accel_bias_g[axis]) ||
            ICM_Abs(accel_bias_g[axis]) > 2.0f) {
            return ICM42688_ERROR_CALIBRATION;
        }
    }
    memmove(handle->calibration_profile.gyro_matrix, gyro_matrix,
            sizeof(handle->calibration_profile.gyro_matrix));
    memmove(handle->calibration_profile.accel_matrix, accel_matrix,
            sizeof(handle->calibration_profile.accel_matrix));
    memmove(handle->calibration_profile.accel_bias_g, accel_bias_g,
            sizeof(handle->calibration_profile.accel_bias_g));
    handle->calibration_profile.flags |= ICM42688_CAL_FLAG_MATRIX;
    ICM_UpdateProfileChecksum(&handle->calibration_profile);
    return ICM42688_OK;
}

ICM42688_Status ICM42688_CalculateAccelSixFace(
    ICM42688_Handle *handle,
    const float face_mean_g[ICM42688_ACCEL_FACE_COUNT][3])
{
    float response[3][3];
    float matrix[3][3];
    float bias[3];
    uint32_t axis;
    uint32_t component;
    if (handle == NULL || face_mean_g == NULL) return ICM42688_ERROR_NULL;
    for (component = 0U; component < 3U; ++component) {
        bias[component] = 0.0f;
        for (axis = 0U; axis < 3U; ++axis) {
            float positive = face_mean_g[axis * 2U][component];
            float negative = face_mean_g[axis * 2U + 1U][component];
            if (!isfinite(positive) || !isfinite(negative)) {
                return ICM42688_ERROR_CALIBRATION;
            }
            response[component][axis] = (positive - negative) * 0.5f;
            bias[component] += (positive + negative) / 6.0f;
        }
    }
    for (axis = 0U; axis < 3U; ++axis) {
        float norm = sqrtf(response[0][axis] * response[0][axis] +
                           response[1][axis] * response[1][axis] +
                           response[2][axis] * response[2][axis]);
        if (norm < ICM_MIN_CALIBRATION_SPAN_G) {
            return ICM42688_ERROR_CALIBRATION;
        }
    }
    if (!ICM_Invert3x3((const float (*)[3])response, matrix)) {
        return ICM42688_ERROR_CALIBRATION;
    }
    {
        ICM42688_Status status = ICM42688_SetCalibrationMatrices(
            handle,
            (const float (*)[3])handle->calibration_profile.gyro_matrix,
            bias, (const float (*)[3])matrix);
        if (status == ICM42688_OK) {
            handle->calibration_profile.flags |=
                ICM42688_CAL_FLAG_ACCEL_SIX_FACE;
            ICM_UpdateProfileChecksum(&handle->calibration_profile);
        }
        return status;
    }
}

ICM42688_Status ICM42688_CalculateGyroReference(
    ICM42688_Handle *handle,
    const float rate_mean_dps[ICM42688_ACCEL_FACE_COUNT][3],
    float reference_rate_dps)
{
    float response[3][3];
    float gyro_matrix[3][3];
    uint32_t axis;
    uint32_t component;
    if (handle == NULL || rate_mean_dps == NULL) {
        return ICM42688_ERROR_NULL;
    }
    if (!isfinite(reference_rate_dps) || reference_rate_dps <= 0.0f) {
        return ICM42688_ERROR_PARAM;
    }
    for (component = 0U; component < 3U; ++component) {
        for (axis = 0U; axis < 3U; ++axis) {
            float positive = rate_mean_dps[axis * 2U][component];
            float negative = rate_mean_dps[axis * 2U + 1U][component];
            if (!isfinite(positive) || !isfinite(negative)) {
                return ICM42688_ERROR_CALIBRATION;
            }
            response[component][axis] =
                (positive - negative) / (2.0f * reference_rate_dps);
        }
    }
    if (!ICM_Invert3x3((const float (*)[3])response, gyro_matrix)) {
        return ICM42688_ERROR_CALIBRATION;
    }
    return ICM42688_SetCalibrationMatrices(
        handle, (const float (*)[3])gyro_matrix,
        handle->calibration_profile.accel_bias_g,
        (const float (*)[3])handle->calibration_profile.accel_matrix);
}

ICM42688_Status ICM42688_AddTemperaturePoint(
    ICM42688_Handle *handle, float temperature_c,
    const float gyro_bias_dps[3])
{
    ICM42688_CalibrationData *profile;
    uint32_t count;
    uint32_t position;
    uint32_t axis;
    if (handle == NULL || gyro_bias_dps == NULL) {
        return ICM42688_ERROR_NULL;
    }
    if (!isfinite(temperature_c) || temperature_c < -40.0f ||
        temperature_c > 100.0f) {
        return ICM42688_ERROR_CALIBRATION;
    }
    for (axis = 0U; axis < 3U; ++axis) {
        if (!isfinite(gyro_bias_dps[axis]) ||
            ICM_Abs(gyro_bias_dps[axis]) > 50.0f) {
            return ICM42688_ERROR_CALIBRATION;
        }
    }

    profile = &handle->calibration_profile;
    count = profile->temperature_point_count;
    for (position = 0U; position < count; ++position) {
        if (ICM_Abs(profile->temperature_points[position].temperature_c -
                    temperature_c) < 0.1f) {
            profile->temperature_points[position].temperature_c = temperature_c;
            memcpy(profile->temperature_points[position].gyro_bias_dps,
                   gyro_bias_dps, sizeof(profile->temperature_points[position].gyro_bias_dps));
            profile->flags |= ICM42688_CAL_FLAG_TEMPERATURE;
            ICM_UpdateProfileChecksum(profile);
            return ICM42688_OK;
        }
        if (temperature_c <
            profile->temperature_points[position].temperature_c) break;
    }
    if (count >= ICM42688_MAX_TEMPERATURE_POINTS) {
        return ICM42688_ERROR_RANGE;
    }
    if (position < count) {
        memmove(&profile->temperature_points[position + 1U],
                &profile->temperature_points[position],
                (count - position) * sizeof(profile->temperature_points[0]));
    }
    profile->temperature_points[position].temperature_c = temperature_c;
    memcpy(profile->temperature_points[position].gyro_bias_dps,
           gyro_bias_dps,
           sizeof(profile->temperature_points[position].gyro_bias_dps));
    profile->temperature_point_count++;
    profile->flags |= ICM42688_CAL_FLAG_TEMPERATURE;
    ICM_UpdateProfileChecksum(profile);
    return ICM42688_OK;
}

void ICM42688_ClearTemperaturePoints(ICM42688_Handle *handle)
{
    if (handle == NULL) return;
    memset(handle->calibration_profile.temperature_points, 0,
           sizeof(handle->calibration_profile.temperature_points));
    handle->calibration_profile.temperature_point_count = 0U;
    handle->calibration_profile.flags &=
        (uint8_t)~ICM42688_CAL_FLAG_TEMPERATURE;
    ICM_UpdateProfileChecksum(&handle->calibration_profile);
}

ICM42688_Status ICM42688_ExportCalibration(
    const ICM42688_Handle *handle, ICM42688_CalibrationData *data)
{
    if (handle == NULL || data == NULL) return ICM42688_ERROR_NULL;
    if (!handle->initialized) return ICM42688_ERROR_PARAM;
    *data = handle->calibration_profile;
    ICM_UpdateProfileChecksum(data);
    return ICM42688_OK;
}

ICM42688_Status ICM42688_ImportCalibration(
    ICM42688_Handle *handle, const ICM42688_CalibrationData *data)
{
    uint32_t checksum;
    uint32_t axis;
    uint32_t point;
    if (handle == NULL || data == NULL) return ICM42688_ERROR_NULL;
    checksum = ICM_Checksum((const uint8_t *)data,
                            offsetof(ICM42688_CalibrationData, checksum));
    if (data->magic != ICM42688_CALIBRATION_MAGIC ||
        data->version != ICM42688_CALIBRATION_VERSION ||
        data->data_size != sizeof(*data) || data->checksum != checksum ||
        data->gyro_range != (uint8_t)handle->config.gyro_range ||
        data->accel_range != (uint8_t)handle->config.accel_range ||
        data->temperature_point_count > ICM42688_MAX_TEMPERATURE_POINTS ||
        (((data->flags & ICM42688_CAL_FLAG_TEMPERATURE) != 0U) !=
         (data->temperature_point_count > 0U)) ||
        (data->flags & (uint8_t)~(ICM42688_CAL_FLAG_GYRO_BIAS |
                                 ICM42688_CAL_FLAG_ACCEL_SIX_FACE |
                                 ICM42688_CAL_FLAG_MATRIX |
                                 ICM42688_CAL_FLAG_TEMPERATURE)) != 0U ||
        !ICM_ValidMatrix(data->gyro_matrix) ||
        !ICM_ValidMatrix(data->accel_matrix)) {
        return ICM42688_ERROR_CALIBRATION;
    }
    for (axis = 0U; axis < 3U; ++axis) {
        if (!isfinite(data->gyro_bias_dps[axis]) ||
            ICM_Abs(data->gyro_bias_dps[axis]) > 50.0f ||
            !isfinite(data->accel_bias_g[axis]) ||
            ICM_Abs(data->accel_bias_g[axis]) > 2.0f) {
            return ICM42688_ERROR_CALIBRATION;
        }
    }
    for (point = 0U; point < data->temperature_point_count; ++point) {
        const ICM42688_TemperaturePoint *temperature_point =
            &data->temperature_points[point];
        if (!isfinite(temperature_point->temperature_c) ||
            temperature_point->temperature_c < -40.0f ||
            temperature_point->temperature_c > 100.0f ||
            (point > 0U && temperature_point->temperature_c <=
                data->temperature_points[point - 1U].temperature_c)) {
            return ICM42688_ERROR_CALIBRATION;
        }
        for (axis = 0U; axis < 3U; ++axis) {
            if (!isfinite(temperature_point->gyro_bias_dps[axis]) ||
                ICM_Abs(temperature_point->gyro_bias_dps[axis]) > 50.0f) {
                return ICM42688_ERROR_CALIBRATION;
            }
        }
    }
    handle->calibration_profile = *data;
    for (axis = 0U; axis < 3U; ++axis) {
        handle->gyro_bias_dps[axis] = data->gyro_bias_dps[axis];
    }
    memset(handle->runtime_bias_correction_dps, 0,
           sizeof(handle->runtime_bias_correction_dps));
    return ICM42688_OK;
}

const ICM42688_Statistics *ICM42688_GetStatistics(
    const ICM42688_Handle *handle)
{
    return handle == NULL ? NULL : &handle->statistics;
}

void ICM42688_ClearStatistics(ICM42688_Handle *handle)
{
    if (handle == NULL) return;
    memset(&handle->statistics, 0, sizeof(handle->statistics));
}

ICM42688_Status ICM42688_GetLastStatus(const ICM42688_Handle *handle)
{
    return handle == NULL ? ICM42688_ERROR_NULL : handle->last_status;
}
