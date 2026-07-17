#ifndef TB6612_H
#define TB6612_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f4xx_hal.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define TB6612_MOTOR_COUNT 2U

typedef enum
{
    TB6612_MOTOR_A = 0,
    TB6612_MOTOR_B = 1
} TB6612_MotorTypeDef;

typedef enum
{
    TB6612_DIRECTION_FORWARD = 0,
    TB6612_DIRECTION_REVERSE = 1
} TB6612_DirectionTypeDef;

typedef enum
{
    TB6612_MODE_COAST = 0,
    TB6612_MODE_FORWARD,
    TB6612_MODE_REVERSE,
    TB6612_MODE_BRAKE
} TB6612_ModeTypeDef;

typedef enum
{
    TB6612_STOP_COAST = 0,
    TB6612_STOP_BRAKE
} TB6612_StopModeTypeDef;

typedef enum
{
    TB6612_STATUS_OK = 0,
    TB6612_STATUS_ERROR_NULL,
    TB6612_STATUS_ERROR_PARAM,
    TB6612_STATUS_ERROR_STATE,
    TB6612_STATUS_ERROR_HAL
} TB6612_StatusTypeDef;

typedef struct
{
    GPIO_TypeDef *in1_port;
    uint16_t in1_pin;
    GPIO_TypeDef *in2_port;
    uint16_t in2_pin;
    TIM_HandleTypeDef *pwm_timer;
    uint32_t pwm_channel;
    bool reverse_polarity;
} TB6612_MotorConfigTypeDef;

typedef struct
{
    GPIO_TypeDef *standby_port;
    uint16_t standby_pin;
    uint32_t wake_stabilization_ms;
    TB6612_MotorConfigTypeDef motor[TB6612_MOTOR_COUNT];
} TB6612_ConfigTypeDef;

typedef struct
{
    TB6612_ConfigTypeDef config;
    TB6612_ModeTypeDef mode[TB6612_MOTOR_COUNT];
    uint8_t duty_percent[TB6612_MOTOR_COUNT];
    uint32_t wake_ready_at_ms;
    bool initialized;
    bool in_standby;
} TB6612_HandleTypeDef;

TB6612_StatusTypeDef TB6612_Init(TB6612_HandleTypeDef *handle,
                                  const TB6612_ConfigTypeDef *config);
TB6612_StatusTypeDef TB6612_DeInit(TB6612_HandleTypeDef *handle);

TB6612_StatusTypeDef TB6612_WakeUp(TB6612_HandleTypeDef *handle);
TB6612_StatusTypeDef TB6612_EnterStandby(TB6612_HandleTypeDef *handle);
bool TB6612_IsInStandby(const TB6612_HandleTypeDef *handle);
bool TB6612_IsReady(const TB6612_HandleTypeDef *handle);

TB6612_StatusTypeDef TB6612_SetDirection(TB6612_HandleTypeDef *handle,
                                          TB6612_MotorTypeDef motor,
                                          TB6612_DirectionTypeDef direction);
TB6612_StatusTypeDef TB6612_SetDuty(TB6612_HandleTypeDef *handle,
                                     TB6612_MotorTypeDef motor,
                                     uint8_t duty_percent);
TB6612_StatusTypeDef TB6612_Run(TB6612_HandleTypeDef *handle,
                                 TB6612_MotorTypeDef motor,
                                 TB6612_DirectionTypeDef direction,
                                 uint8_t duty_percent);
TB6612_StatusTypeDef TB6612_SetSignedDuty(TB6612_HandleTypeDef *handle,
                                           TB6612_MotorTypeDef motor,
                                           int16_t signed_duty_percent);
TB6612_StatusTypeDef TB6612_SetSignedDuties(TB6612_HandleTypeDef *handle,
                                             int16_t motor_a_duty_percent,
                                             int16_t motor_b_duty_percent);

TB6612_StatusTypeDef TB6612_Coast(TB6612_HandleTypeDef *handle,
                                   TB6612_MotorTypeDef motor);
TB6612_StatusTypeDef TB6612_Brake(TB6612_HandleTypeDef *handle,
                                   TB6612_MotorTypeDef motor);
TB6612_StatusTypeDef TB6612_StopAll(TB6612_HandleTypeDef *handle,
                                     TB6612_StopModeTypeDef stop_mode);

uint8_t TB6612_GetDuty(const TB6612_HandleTypeDef *handle,
                        TB6612_MotorTypeDef motor);
TB6612_ModeTypeDef TB6612_GetMode(const TB6612_HandleTypeDef *handle,
                                   TB6612_MotorTypeDef motor);

#ifdef __cplusplus
}
#endif

#endif
