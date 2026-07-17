#ifndef ICM42688_H
#define ICM42688_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f4xx_hal.h"
#include <stdbool.h>
#include <stdint.h>

#define ICM42688_WHO_AM_I_VALUE 0x47U

typedef enum { ICM42688_OK = 0, ICM42688_ERROR_NULL, ICM42688_ERROR_PARAM, ICM42688_ERROR_ID, ICM42688_ERROR_HAL } ICM42688_Status;
typedef enum { ICM42688_GYRO_2000DPS = 0, ICM42688_GYRO_1000DPS, ICM42688_GYRO_500DPS, ICM42688_GYRO_250DPS, ICM42688_GYRO_125DPS, ICM42688_GYRO_62_5DPS, ICM42688_GYRO_31_25DPS, ICM42688_GYRO_15_625DPS } ICM42688_GyroRange;
typedef enum { ICM42688_ACCEL_16G = 0, ICM42688_ACCEL_8G, ICM42688_ACCEL_4G, ICM42688_ACCEL_2G } ICM42688_AccelRange;

typedef struct {
    float temperature_c;
    float accel_g[3];
    float gyro_dps[3];
    int16_t accel_raw[3];
    int16_t gyro_raw[3];
} ICM42688_Data;

typedef struct {
    SPI_HandleTypeDef *spi;
    GPIO_TypeDef *cs_port;
    uint16_t cs_pin;
    uint32_t timeout_ms;
    ICM42688_GyroRange gyro_range;
    ICM42688_AccelRange accel_range;
} ICM42688_Config;

typedef struct {
    ICM42688_Config config;
    float gyro_lsb_per_dps;
    float accel_lsb_per_g;
    float gyro_bias_dps[3];
    bool initialized;
} ICM42688_Handle;

ICM42688_Status ICM42688_Init(ICM42688_Handle *handle, const ICM42688_Config *config);
ICM42688_Status ICM42688_Read(ICM42688_Handle *handle, ICM42688_Data *data);
ICM42688_Status ICM42688_CalibrateGyro(ICM42688_Handle *handle,
                                       uint16_t sample_count,
                                       uint32_t sample_interval_ms);
ICM42688_Status ICM42688_ReadRegister(ICM42688_Handle *handle, uint8_t reg, uint8_t *value);
ICM42688_Status ICM42688_WriteRegister(ICM42688_Handle *handle, uint8_t reg, uint8_t value);
void ICM42688_SetGyroBias(ICM42688_Handle *handle, float x, float y, float z);

#ifdef __cplusplus
}
#endif
#endif
