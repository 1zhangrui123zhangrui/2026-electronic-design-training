#include "icm42688.h"

#define ICM_DEVICE_CONFIG  0x11U
#define ICM_TEMP_DATA1     0x1DU
#define ICM_PWR_MGMT0      0x4EU
#define ICM_GYRO_CONFIG0   0x4FU
#define ICM_ACCEL_CONFIG0  0x50U
#define ICM_WHO_AM_I       0x75U
#define ICM_REG_BANK_SEL   0x76U
#define ICM_SPI_READ       0x80U
#define ICM_ODR_1KHZ       0x06U

static void ICM_Select(ICM42688_Handle *h, GPIO_PinState state)
{
    HAL_GPIO_WritePin(h->config.cs_port, h->config.cs_pin, state);
}

static ICM42688_Status ICM_Transfer(ICM42688_Handle *h, uint8_t reg,
                                    uint8_t *data, uint16_t length, bool read)
{
    HAL_StatusTypeDef result;
    uint8_t address = read ? (uint8_t)(reg | ICM_SPI_READ) : reg;
    ICM_Select(h, GPIO_PIN_RESET);
    result = HAL_SPI_Transmit(h->config.spi, &address, 1U, h->config.timeout_ms);
    if (result == HAL_OK) {
        result = read ? HAL_SPI_Receive(h->config.spi, data, length, h->config.timeout_ms)
                      : HAL_SPI_Transmit(h->config.spi, data, length, h->config.timeout_ms);
    }
    ICM_Select(h, GPIO_PIN_SET);
    return result == HAL_OK ? ICM42688_OK : ICM42688_ERROR_HAL;
}

ICM42688_Status ICM42688_ReadRegister(ICM42688_Handle *h, uint8_t reg, uint8_t *value)
{
    if (h == NULL || value == NULL) return ICM42688_ERROR_NULL;
    if (h->config.spi == NULL) return ICM42688_ERROR_PARAM;
    return ICM_Transfer(h, reg, value, 1U, true);
}

ICM42688_Status ICM42688_WriteRegister(ICM42688_Handle *h, uint8_t reg, uint8_t value)
{
    if (h == NULL) return ICM42688_ERROR_NULL;
    if (h->config.spi == NULL) return ICM42688_ERROR_PARAM;
    return ICM_Transfer(h, reg, &value, 1U, false);
}

ICM42688_Status ICM42688_Init(ICM42688_Handle *h, const ICM42688_Config *config)
{
    uint8_t id;
    static const float gyro_scale[] = {16.4f, 32.8f, 65.5f, 131.0f, 262.0f, 524.3f, 1048.6f, 2097.2f};
    static const float accel_scale[] = {2048.0f, 4096.0f, 8192.0f, 16384.0f};
    if (h == NULL || config == NULL) return ICM42688_ERROR_NULL;
    if (config->spi == NULL || config->spi->Instance == NULL ||
        config->cs_port == NULL || config->cs_pin == 0U ||
        config->gyro_range > ICM42688_GYRO_15_625DPS ||
        config->accel_range > ICM42688_ACCEL_2G) return ICM42688_ERROR_PARAM;

    h->config = *config;
    h->gyro_lsb_per_dps = gyro_scale[config->gyro_range];
    h->accel_lsb_per_g = accel_scale[config->accel_range];
    h->gyro_bias_dps[0] = h->gyro_bias_dps[1] = h->gyro_bias_dps[2] = 0.0f;
    h->initialized = false;
    ICM_Select(h, GPIO_PIN_SET);
    HAL_Delay(2U);

    if (ICM42688_WriteRegister(h, ICM_DEVICE_CONFIG, 0x01U) != ICM42688_OK) return ICM42688_ERROR_HAL;
    HAL_Delay(2U);
    if (ICM42688_WriteRegister(h, ICM_REG_BANK_SEL, 0x00U) != ICM42688_OK) return ICM42688_ERROR_HAL;
    if (ICM42688_ReadRegister(h, ICM_WHO_AM_I, &id) != ICM42688_OK) return ICM42688_ERROR_HAL;
    if (id != ICM42688_WHO_AM_I_VALUE) return ICM42688_ERROR_ID;

    if (ICM42688_WriteRegister(h, ICM_GYRO_CONFIG0,
        (uint8_t)(((uint8_t)config->gyro_range << 5U) | ICM_ODR_1KHZ)) != ICM42688_OK) return ICM42688_ERROR_HAL;
    if (ICM42688_WriteRegister(h, ICM_ACCEL_CONFIG0,
        (uint8_t)(((uint8_t)config->accel_range << 5U) | ICM_ODR_1KHZ)) != ICM42688_OK) return ICM42688_ERROR_HAL;
    if (ICM42688_WriteRegister(h, ICM_PWR_MGMT0, 0x0FU) != ICM42688_OK) return ICM42688_ERROR_HAL;
    HAL_Delay(50U);
    h->initialized = true;
    return ICM42688_OK;
}

ICM42688_Status ICM42688_Read(ICM42688_Handle *h, ICM42688_Data *data)
{
    uint8_t b[14];
    int16_t temp;
    uint32_t i;
    ICM42688_Status status;
    if (h == NULL || data == NULL) return ICM42688_ERROR_NULL;
    if (!h->initialized) return ICM42688_ERROR_PARAM;
    status = ICM_Transfer(h, ICM_TEMP_DATA1, b, sizeof(b), true);
    if (status != ICM42688_OK) return status;

    temp = (int16_t)((uint16_t)b[0] << 8U | b[1]);
    data->temperature_c = (float)temp / 132.48f + 25.0f;
    for (i = 0U; i < 3U; ++i) {
        data->accel_raw[i] = (int16_t)((uint16_t)b[2U + i * 2U] << 8U | b[3U + i * 2U]);
        data->gyro_raw[i] = (int16_t)((uint16_t)b[8U + i * 2U] << 8U | b[9U + i * 2U]);
        data->accel_g[i] = (float)data->accel_raw[i] / h->accel_lsb_per_g;
        data->gyro_dps[i] = (float)data->gyro_raw[i] / h->gyro_lsb_per_dps - h->gyro_bias_dps[i];
    }
    return ICM42688_OK;
}

ICM42688_Status ICM42688_CalibrateGyro(ICM42688_Handle *h, uint16_t count, uint32_t interval_ms)
{
    ICM42688_Data data;
    float sum[3] = {0.0f, 0.0f, 0.0f};
    uint16_t i;
    uint32_t axis;
    if (h == NULL) return ICM42688_ERROR_NULL;
    if (!h->initialized || count == 0U) return ICM42688_ERROR_PARAM;
    ICM42688_SetGyroBias(h, 0.0f, 0.0f, 0.0f);
    for (i = 0U; i < count; ++i) {
        ICM42688_Status status = ICM42688_Read(h, &data);
        if (status != ICM42688_OK) return status;
        for (axis = 0U; axis < 3U; ++axis) sum[axis] += data.gyro_dps[axis];
        if (interval_ms > 0U) HAL_Delay(interval_ms);
    }
    for (axis = 0U; axis < 3U; ++axis) h->gyro_bias_dps[axis] = sum[axis] / (float)count;
    return ICM42688_OK;
}

void ICM42688_SetGyroBias(ICM42688_Handle *h, float x, float y, float z)
{
    if (h == NULL) return;
    h->gyro_bias_dps[0] = x;
    h->gyro_bias_dps[1] = y;
    h->gyro_bias_dps[2] = z;
}
