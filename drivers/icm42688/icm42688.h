#ifndef ICM42688_H
#define ICM42688_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f4xx_hal.h"
#include <stdbool.h>
#include <stdint.h>

#define ICM42688_WHO_AM_I_VALUE 0x47U
#define ICM42688_CALIBRATION_MAGIC 0x49434D34UL
#define ICM42688_CALIBRATION_VERSION 2U
#define ICM42688_MAX_TEMPERATURE_POINTS 8U
#define ICM42688_ACCEL_FACE_COUNT 6U
#define ICM42688_CAL_FLAG_GYRO_BIAS 0x01U
#define ICM42688_CAL_FLAG_ACCEL_SIX_FACE 0x02U
#define ICM42688_CAL_FLAG_MATRIX 0x04U
#define ICM42688_CAL_FLAG_TEMPERATURE 0x08U

typedef enum {
    ICM42688_OK = 0,
    ICM42688_ERROR_NULL,
    ICM42688_ERROR_PARAM,
    ICM42688_ERROR_ID,
    ICM42688_ERROR_HAL,
    ICM42688_BUSY,
    ICM42688_ERROR_NOT_READY,
    ICM42688_ERROR_VERIFY,
    ICM42688_ERROR_MOTION,
    ICM42688_ERROR_CALIBRATION,
    ICM42688_ERROR_RANGE,
    ICM42688_ERROR_INSUFFICIENT_DATA
} ICM42688_Status;

typedef enum {
    ICM42688_GYRO_2000DPS = 0,
    ICM42688_GYRO_1000DPS,
    ICM42688_GYRO_500DPS,
    ICM42688_GYRO_250DPS,
    ICM42688_GYRO_125DPS,
    ICM42688_GYRO_62_5DPS,
    ICM42688_GYRO_31_25DPS,
    ICM42688_GYRO_15_625DPS
} ICM42688_GyroRange;

typedef enum {
    ICM42688_ACCEL_16G = 0,
    ICM42688_ACCEL_8G,
    ICM42688_ACCEL_4G,
    ICM42688_ACCEL_2G
} ICM42688_AccelRange;

typedef enum {
    ICM42688_ODR_1KHZ = 0x06,
    ICM42688_ODR_500HZ = 0x0F,
    ICM42688_ODR_200HZ = 0x07,
    ICM42688_ODR_100HZ = 0x08,
    ICM42688_ODR_50HZ = 0x09,
    ICM42688_ODR_25HZ = 0x0A,
    ICM42688_ODR_12_5HZ = 0x0B
} ICM42688_Odr;

typedef enum {
    ICM42688_FILTER_ODR_DIV_2 = 0,
    ICM42688_FILTER_ODR_DIV_4,
    ICM42688_FILTER_ODR_DIV_5,
    ICM42688_FILTER_ODR_DIV_8,
    ICM42688_FILTER_ODR_DIV_10,
    ICM42688_FILTER_ODR_DIV_16,
    ICM42688_FILTER_ODR_DIV_20,
    ICM42688_FILTER_ODR_DIV_40
} ICM42688_FilterBandwidth;

typedef enum {
    ICM42688_AXIS_X = 0,
    ICM42688_AXIS_Y = 1,
    ICM42688_AXIS_Z = 2
} ICM42688_Axis;

typedef enum {
    ICM42688_ACCEL_FACE_POS_X = 0,
    ICM42688_ACCEL_FACE_NEG_X,
    ICM42688_ACCEL_FACE_POS_Y,
    ICM42688_ACCEL_FACE_NEG_Y,
    ICM42688_ACCEL_FACE_POS_Z,
    ICM42688_ACCEL_FACE_NEG_Z
} ICM42688_AccelFace;

typedef uint32_t (*ICM42688_GetTimeUs)(void *user_context);

typedef struct {
    float temperature_c;
    float accel_g[3];
    float gyro_dps[3];
    float accel_uncalibrated_g[3];
    float gyro_uncalibrated_dps[3];
    float applied_gyro_bias_dps[3];
    int16_t accel_raw[3];
    int16_t gyro_raw[3];
    uint32_t timestamp_ms;
    uint32_t timestamp_us;
    uint32_t sequence;
    float dt_s;
    uint16_t dropped_samples;
    uint8_t calibration_flags;
    bool gyro_saturated;
    bool temperature_compensated;
    bool calibration_valid;
    bool stationary;
    bool runtime_bias_tracking;
} ICM42688_Data;

typedef struct {
    uint32_t window_ms;
    uint8_t required_consecutive_windows;
    float max_gyro_mean_dps;
    float accel_norm_tolerance_g;
    float max_gyro_variance_dps2;
    float max_accel_variance_g2;
} ICM42688_StationaryConfig;

typedef struct {
    bool stationary;
    bool current_window_valid;
    uint8_t consecutive_valid_windows;
    uint32_t sample_count;
    uint32_t window_dropped_samples;
    uint32_t window_start_us;
    float gyro_mean_dps[3];
    float accel_mean_g[3];
    float gyro_variance_dps2[3];
    float accel_variance_g2[3];
    float gyro_mean_norm_dps;
    float accel_mean_norm_g;
    float gyro_sum[3];
    float accel_sum[3];
    float gyro_sum_square[3];
    float accel_sum_square[3];
} ICM42688_StationaryState;

typedef struct {
    float temperature_c;
    float gyro_bias_dps[3];
} ICM42688_TemperaturePoint;

typedef struct {
    uint32_t magic;
    uint16_t version;
    uint16_t data_size;
    uint8_t gyro_range;
    uint8_t accel_range;
    uint8_t temperature_point_count;
    uint8_t flags;
    float gyro_bias_dps[3];
    float gyro_matrix[3][3];
    float accel_bias_g[3];
    float accel_matrix[3][3];
    ICM42688_TemperaturePoint temperature_points[
        ICM42688_MAX_TEMPERATURE_POINTS];
    uint32_t checksum;
} ICM42688_CalibrationData;

typedef struct {
    SPI_HandleTypeDef *spi;
    GPIO_TypeDef *cs_port;
    uint16_t cs_pin;
    uint32_t timeout_ms;
    ICM42688_GyroRange gyro_range;
    ICM42688_AccelRange accel_range;
    ICM42688_Odr odr;
    ICM42688_FilterBandwidth gyro_filter;
    ICM42688_FilterBandwidth accel_filter;
    ICM42688_Axis axis_map[3];
    int8_t axis_sign[3];
    uint16_t data_ready_pin;
    bool use_data_ready_interrupt;
    ICM42688_GetTimeUs get_time_us;
    void *time_context;
    bool auto_recover;
    uint8_t max_consecutive_errors;
    uint32_t recovery_interval_ms;
    ICM42688_StationaryConfig stationary;
    bool enable_runtime_bias_tracking;
    float runtime_bias_learning_rate;
} ICM42688_Config;

typedef struct {
    uint32_t spi_errors;
    uint32_t register_reads;
    uint32_t register_writes;
    uint32_t samples;
    uint32_t not_ready_reads;
    uint32_t data_ready_events;
    uint32_t dropped_samples;
    uint32_t dt_anomalies;
    uint32_t gyro_saturations;
    uint32_t register_verify_failures;
    uint32_t recoveries;
    uint32_t calibration_successes;
    uint32_t calibration_failures;
    uint32_t stationary_windows;
    uint32_t runtime_bias_updates;
    uint32_t last_hal_error;
    uint8_t consecutive_errors;
} ICM42688_Statistics;

typedef struct {
    bool active;
    uint16_t target_samples;
    uint16_t accepted_samples;
    uint16_t rejected_samples;
    uint16_t max_rejected_samples;
    uint32_t interval_ms;
    uint32_t last_sample_ms;
    uint32_t stationary_windows_at_start;
    float max_gyro_dps;
    float accel_tolerance_g;
    float sum_dps[3];
    float previous_bias_dps[3];
} ICM42688_CalibrationState;

typedef struct {
    ICM42688_Config config;
    float gyro_lsb_per_dps;
    float accel_lsb_per_g;
    float gyro_bias_dps[3];
    float runtime_bias_correction_dps[3];
    ICM42688_CalibrationData calibration_profile;
    ICM42688_StationaryState stationary_state;
    volatile uint32_t pending_data_ready;
    volatile uint32_t latest_data_ready_us;
    bool initialized;
    bool recovery_pending;
    uint32_t sample_sequence;
    uint32_t last_sample_timestamp_us;
    uint32_t expected_period_us;
    uint32_t last_recovery_ms;
    ICM42688_Status last_status;
    ICM42688_Statistics statistics;
    ICM42688_CalibrationState calibration;
} ICM42688_Handle;

void ICM42688_DefaultConfig(ICM42688_Config *config,
                            SPI_HandleTypeDef *spi,
                            GPIO_TypeDef *cs_port,
                            uint16_t cs_pin);
ICM42688_Status ICM42688_Init(ICM42688_Handle *handle,
                              const ICM42688_Config *config);
ICM42688_Status ICM42688_DeInit(ICM42688_Handle *handle);
ICM42688_Status ICM42688_Recover(ICM42688_Handle *handle);
ICM42688_Status ICM42688_Process(ICM42688_Handle *handle, uint32_t now_ms);

ICM42688_Status ICM42688_Read(ICM42688_Handle *handle, ICM42688_Data *data);
ICM42688_Status ICM42688_ReadIfReady(ICM42688_Handle *handle,
                                     ICM42688_Data *data);
void ICM42688_EXTICallback(ICM42688_Handle *handle, uint16_t gpio_pin);
bool ICM42688_IsDataReady(const ICM42688_Handle *handle);
uint32_t ICM42688_GetExpectedPeriodUs(const ICM42688_Handle *handle);

ICM42688_Status ICM42688_ReadRegister(ICM42688_Handle *handle,
                                      uint8_t reg, uint8_t *value);
ICM42688_Status ICM42688_WriteRegister(ICM42688_Handle *handle,
                                       uint8_t reg, uint8_t value);
ICM42688_Status ICM42688_GetWhoAmI(ICM42688_Handle *handle, uint8_t *value);

ICM42688_Status ICM42688_StartGyroCalibration(
    ICM42688_Handle *handle, uint16_t sample_count,
    uint32_t sample_interval_ms, float max_gyro_dps,
    float accel_tolerance_g);
ICM42688_Status ICM42688_CalibrationProcess(ICM42688_Handle *handle,
                                            uint32_t now_ms);
void ICM42688_CancelCalibration(ICM42688_Handle *handle);
bool ICM42688_IsCalibrationBusy(const ICM42688_Handle *handle);
ICM42688_Status ICM42688_CalibrateGyro(ICM42688_Handle *handle,
                                       uint16_t sample_count,
                                       uint32_t sample_interval_ms);
bool ICM42688_IsStationary(const ICM42688_Data *data,
                           float max_gyro_dps,
                           float accel_tolerance_g);
const ICM42688_StationaryState *ICM42688_GetStationaryState(
    const ICM42688_Handle *handle);

void ICM42688_ResetCalibration(ICM42688_Handle *handle);
void ICM42688_SetGyroBias(ICM42688_Handle *handle,
                          float x, float y, float z);
void ICM42688_GetGyroBias(const ICM42688_Handle *handle, float bias_dps[3]);
ICM42688_Status ICM42688_SetCalibrationMatrices(
    ICM42688_Handle *handle, const float gyro_matrix[3][3],
    const float accel_bias_g[3], const float accel_matrix[3][3]);
ICM42688_Status ICM42688_CalculateAccelSixFace(
    ICM42688_Handle *handle,
    const float face_mean_g[ICM42688_ACCEL_FACE_COUNT][3]);
ICM42688_Status ICM42688_CalculateGyroReference(
    ICM42688_Handle *handle,
    const float rate_mean_dps[ICM42688_ACCEL_FACE_COUNT][3],
    float reference_rate_dps);
ICM42688_Status ICM42688_AddTemperaturePoint(
    ICM42688_Handle *handle, float temperature_c,
    const float gyro_bias_dps[3]);
void ICM42688_ClearTemperaturePoints(ICM42688_Handle *handle);
ICM42688_Status ICM42688_ExportCalibration(
    const ICM42688_Handle *handle, ICM42688_CalibrationData *data);
ICM42688_Status ICM42688_ImportCalibration(
    ICM42688_Handle *handle, const ICM42688_CalibrationData *data);

const ICM42688_Statistics *ICM42688_GetStatistics(
    const ICM42688_Handle *handle);
void ICM42688_ClearStatistics(ICM42688_Handle *handle);
ICM42688_Status ICM42688_GetLastStatus(const ICM42688_Handle *handle);

#ifdef __cplusplus
}
#endif
#endif
