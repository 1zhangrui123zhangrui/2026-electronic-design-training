#include "tb6612.h"

static bool TB6612_IsValidMotor(TB6612_MotorTypeDef motor)
{
    return ((motor == TB6612_MOTOR_A) || (motor == TB6612_MOTOR_B));
}

static bool TB6612_IsValidChannel(uint32_t channel)
{
    return ((channel == TIM_CHANNEL_1) || (channel == TIM_CHANNEL_2) ||
            (channel == TIM_CHANNEL_3) || (channel == TIM_CHANNEL_4));
}

static bool TB6612_IsValidPin(GPIO_TypeDef *port, uint16_t pin)
{
    return ((port != NULL) && (pin != 0U));
}

static bool TB6612_IsValidConfig(const TB6612_ConfigTypeDef *config)
{
    uint32_t i;

    if ((config == NULL) ||
        !TB6612_IsValidPin(config->standby_port, config->standby_pin))
    {
        return false;
    }

    for (i = 0U; i < TB6612_MOTOR_COUNT; ++i)
    {
        const TB6612_MotorConfigTypeDef *motor = &config->motor[i];

        if (!TB6612_IsValidPin(motor->in1_port, motor->in1_pin) ||
            !TB6612_IsValidPin(motor->in2_port, motor->in2_pin) ||
            (motor->pwm_timer == NULL) ||
            (motor->pwm_timer->Instance == NULL) ||
            !TB6612_IsValidChannel(motor->pwm_channel))
        {
            return false;
        }
    }

    if ((config->motor[TB6612_MOTOR_A].pwm_timer ==
         config->motor[TB6612_MOTOR_B].pwm_timer) &&
        (config->motor[TB6612_MOTOR_A].pwm_channel ==
         config->motor[TB6612_MOTOR_B].pwm_channel))
    {
        return false;
    }

    return true;
}

static TB6612_StatusTypeDef TB6612_CheckHandle(
    const TB6612_HandleTypeDef *handle)
{
    if (handle == NULL)
    {
        return TB6612_STATUS_ERROR_NULL;
    }

    if (!handle->initialized)
    {
        return TB6612_STATUS_ERROR_STATE;
    }

    return TB6612_STATUS_OK;
}

static void TB6612_WritePin(GPIO_TypeDef *port, uint16_t pin, bool high)
{
    HAL_GPIO_WritePin(port, pin, high ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void TB6612_WritePwm(TB6612_HandleTypeDef *handle,
                             TB6612_MotorTypeDef motor,
                             uint8_t duty_percent)
{
    TB6612_MotorConfigTypeDef *motor_config = &handle->config.motor[motor];
    uint32_t auto_reload = __HAL_TIM_GET_AUTORELOAD(motor_config->pwm_timer);
    uint32_t compare = (uint32_t)(((uint64_t)auto_reload * duty_percent + 50U) /
                                  100U);

    __HAL_TIM_SET_COMPARE(motor_config->pwm_timer,
                          motor_config->pwm_channel,
                          compare);
    handle->duty_percent[motor] = duty_percent;
}

static void TB6612_WriteDirectionPins(TB6612_HandleTypeDef *handle,
                                       TB6612_MotorTypeDef motor,
                                       TB6612_DirectionTypeDef direction)
{
    TB6612_MotorConfigTypeDef *motor_config = &handle->config.motor[motor];
    bool in1_high = (direction == TB6612_DIRECTION_FORWARD);

    if (motor_config->reverse_polarity)
    {
        in1_high = !in1_high;
    }

    TB6612_WritePin(motor_config->in1_port, motor_config->in1_pin, in1_high);
    TB6612_WritePin(motor_config->in2_port, motor_config->in2_pin, !in1_high);
}

TB6612_StatusTypeDef TB6612_Init(TB6612_HandleTypeDef *handle,
                                  const TB6612_ConfigTypeDef *config)
{
    HAL_StatusTypeDef hal_status;
    uint32_t i;

    if ((handle == NULL) || (config == NULL))
    {
        return TB6612_STATUS_ERROR_NULL;
    }

    if (!TB6612_IsValidConfig(config))
    {
        return TB6612_STATUS_ERROR_PARAM;
    }

    handle->config = *config;
    handle->initialized = false;
    handle->in_standby = true;

    TB6612_WritePin(handle->config.standby_port,
                    handle->config.standby_pin,
                    false);

    for (i = 0U; i < TB6612_MOTOR_COUNT; ++i)
    {
        TB6612_MotorConfigTypeDef *motor = &handle->config.motor[i];

        TB6612_WritePin(motor->in1_port, motor->in1_pin, false);
        TB6612_WritePin(motor->in2_port, motor->in2_pin, false);
        __HAL_TIM_SET_COMPARE(motor->pwm_timer, motor->pwm_channel, 0U);
        handle->mode[i] = TB6612_MODE_COAST;
        handle->duty_percent[i] = 0U;
    }

    hal_status = HAL_TIM_PWM_Start(
        handle->config.motor[TB6612_MOTOR_A].pwm_timer,
        handle->config.motor[TB6612_MOTOR_A].pwm_channel);
    if (hal_status != HAL_OK)
    {
        return TB6612_STATUS_ERROR_HAL;
    }

    hal_status = HAL_TIM_PWM_Start(
        handle->config.motor[TB6612_MOTOR_B].pwm_timer,
        handle->config.motor[TB6612_MOTOR_B].pwm_channel);
    if (hal_status != HAL_OK)
    {
        (void)HAL_TIM_PWM_Stop(
            handle->config.motor[TB6612_MOTOR_A].pwm_timer,
            handle->config.motor[TB6612_MOTOR_A].pwm_channel);
        return TB6612_STATUS_ERROR_HAL;
    }

    handle->initialized = true;
    return TB6612_STATUS_OK;
}

TB6612_StatusTypeDef TB6612_DeInit(TB6612_HandleTypeDef *handle)
{
    HAL_StatusTypeDef motor_a_status;
    HAL_StatusTypeDef motor_b_status;
    TB6612_StatusTypeDef status = TB6612_CheckHandle(handle);

    if (status != TB6612_STATUS_OK)
    {
        return status;
    }

    (void)TB6612_EnterStandby(handle);

    motor_a_status = HAL_TIM_PWM_Stop(
        handle->config.motor[TB6612_MOTOR_A].pwm_timer,
        handle->config.motor[TB6612_MOTOR_A].pwm_channel);
    motor_b_status = HAL_TIM_PWM_Stop(
        handle->config.motor[TB6612_MOTOR_B].pwm_timer,
        handle->config.motor[TB6612_MOTOR_B].pwm_channel);

    handle->initialized = false;

    if ((motor_a_status != HAL_OK) || (motor_b_status != HAL_OK))
    {
        return TB6612_STATUS_ERROR_HAL;
    }

    return TB6612_STATUS_OK;
}

TB6612_StatusTypeDef TB6612_WakeUp(TB6612_HandleTypeDef *handle)
{
    TB6612_StatusTypeDef status = TB6612_CheckHandle(handle);

    if (status != TB6612_STATUS_OK)
    {
        return status;
    }

    TB6612_WritePin(handle->config.standby_port,
                    handle->config.standby_pin,
                    true);
    handle->in_standby = false;
    return TB6612_STATUS_OK;
}

TB6612_StatusTypeDef TB6612_EnterStandby(TB6612_HandleTypeDef *handle)
{
    TB6612_StatusTypeDef status = TB6612_CheckHandle(handle);

    if (status != TB6612_STATUS_OK)
    {
        return status;
    }

    (void)TB6612_StopAll(handle, TB6612_STOP_COAST);
    TB6612_WritePin(handle->config.standby_port,
                    handle->config.standby_pin,
                    false);
    handle->in_standby = true;
    return TB6612_STATUS_OK;
}

bool TB6612_IsInStandby(const TB6612_HandleTypeDef *handle)
{
    return ((handle == NULL) || !handle->initialized || handle->in_standby);
}

TB6612_StatusTypeDef TB6612_SetDirection(TB6612_HandleTypeDef *handle,
                                          TB6612_MotorTypeDef motor,
                                          TB6612_DirectionTypeDef direction)
{
    uint8_t duty_percent;
    TB6612_StatusTypeDef status = TB6612_CheckHandle(handle);

    if (status != TB6612_STATUS_OK)
    {
        return status;
    }

    if (!TB6612_IsValidMotor(motor) ||
        ((direction != TB6612_DIRECTION_FORWARD) &&
         (direction != TB6612_DIRECTION_REVERSE)))
    {
        return TB6612_STATUS_ERROR_PARAM;
    }

    duty_percent = handle->duty_percent[motor];
    if ((handle->mode[motor] == TB6612_MODE_COAST) ||
        (handle->mode[motor] == TB6612_MODE_BRAKE))
    {
        duty_percent = 0U;
    }

    TB6612_WritePwm(handle, motor, 0U);
    TB6612_WriteDirectionPins(handle, motor, direction);
    handle->mode[motor] = (direction == TB6612_DIRECTION_FORWARD)
                              ? TB6612_MODE_FORWARD
                              : TB6612_MODE_REVERSE;
    TB6612_WritePwm(handle, motor, duty_percent);

    return TB6612_STATUS_OK;
}

TB6612_StatusTypeDef TB6612_SetDuty(TB6612_HandleTypeDef *handle,
                                     TB6612_MotorTypeDef motor,
                                     uint8_t duty_percent)
{
    TB6612_StatusTypeDef status = TB6612_CheckHandle(handle);

    if (status != TB6612_STATUS_OK)
    {
        return status;
    }

    if (!TB6612_IsValidMotor(motor) || (duty_percent > 100U))
    {
        return TB6612_STATUS_ERROR_PARAM;
    }

    if ((duty_percent > 0U) &&
        ((handle->mode[motor] == TB6612_MODE_COAST) ||
         (handle->mode[motor] == TB6612_MODE_BRAKE)))
    {
        return TB6612_STATUS_ERROR_STATE;
    }

    TB6612_WritePwm(handle, motor, duty_percent);
    return TB6612_STATUS_OK;
}

TB6612_StatusTypeDef TB6612_Run(TB6612_HandleTypeDef *handle,
                                 TB6612_MotorTypeDef motor,
                                 TB6612_DirectionTypeDef direction,
                                 uint8_t duty_percent)
{
    TB6612_StatusTypeDef status = TB6612_CheckHandle(handle);

    if (status != TB6612_STATUS_OK)
    {
        return status;
    }

    if (!TB6612_IsValidMotor(motor) || (duty_percent > 100U) ||
        ((direction != TB6612_DIRECTION_FORWARD) &&
         (direction != TB6612_DIRECTION_REVERSE)))
    {
        return TB6612_STATUS_ERROR_PARAM;
    }

    TB6612_WritePwm(handle, motor, 0U);
    TB6612_WriteDirectionPins(handle, motor, direction);
    handle->mode[motor] = (direction == TB6612_DIRECTION_FORWARD)
                              ? TB6612_MODE_FORWARD
                              : TB6612_MODE_REVERSE;
    TB6612_WritePwm(handle, motor, duty_percent);

    return TB6612_STATUS_OK;
}

TB6612_StatusTypeDef TB6612_SetSignedDuty(TB6612_HandleTypeDef *handle,
                                           TB6612_MotorTypeDef motor,
                                           int16_t signed_duty_percent)
{
    if ((signed_duty_percent < -100) || (signed_duty_percent > 100))
    {
        return TB6612_STATUS_ERROR_PARAM;
    }

    if (signed_duty_percent == 0)
    {
        return TB6612_Coast(handle, motor);
    }

    if (signed_duty_percent > 0)
    {
        return TB6612_Run(handle,
                          motor,
                          TB6612_DIRECTION_FORWARD,
                          (uint8_t)signed_duty_percent);
    }

    return TB6612_Run(handle,
                      motor,
                      TB6612_DIRECTION_REVERSE,
                      (uint8_t)(-signed_duty_percent));
}

TB6612_StatusTypeDef TB6612_SetSignedDuties(TB6612_HandleTypeDef *handle,
                                             int16_t motor_a_duty_percent,
                                             int16_t motor_b_duty_percent)
{
    TB6612_StatusTypeDef status;

    if ((motor_a_duty_percent < -100) || (motor_a_duty_percent > 100) ||
        (motor_b_duty_percent < -100) || (motor_b_duty_percent > 100))
    {
        return TB6612_STATUS_ERROR_PARAM;
    }

    status = TB6612_SetSignedDuty(handle,
                                  TB6612_MOTOR_A,
                                  motor_a_duty_percent);
    if (status != TB6612_STATUS_OK)
    {
        return status;
    }

    return TB6612_SetSignedDuty(handle,
                                TB6612_MOTOR_B,
                                motor_b_duty_percent);
}

TB6612_StatusTypeDef TB6612_Coast(TB6612_HandleTypeDef *handle,
                                   TB6612_MotorTypeDef motor)
{
    TB6612_MotorConfigTypeDef *motor_config;
    TB6612_StatusTypeDef status = TB6612_CheckHandle(handle);

    if (status != TB6612_STATUS_OK)
    {
        return status;
    }

    if (!TB6612_IsValidMotor(motor))
    {
        return TB6612_STATUS_ERROR_PARAM;
    }

    motor_config = &handle->config.motor[motor];
    TB6612_WritePwm(handle, motor, 0U);
    TB6612_WritePin(motor_config->in1_port, motor_config->in1_pin, false);
    TB6612_WritePin(motor_config->in2_port, motor_config->in2_pin, false);
    handle->mode[motor] = TB6612_MODE_COAST;

    return TB6612_STATUS_OK;
}

TB6612_StatusTypeDef TB6612_Brake(TB6612_HandleTypeDef *handle,
                                   TB6612_MotorTypeDef motor)
{
    TB6612_MotorConfigTypeDef *motor_config;
    TB6612_StatusTypeDef status = TB6612_CheckHandle(handle);

    if (status != TB6612_STATUS_OK)
    {
        return status;
    }

    if (!TB6612_IsValidMotor(motor))
    {
        return TB6612_STATUS_ERROR_PARAM;
    }

    motor_config = &handle->config.motor[motor];
    TB6612_WritePwm(handle, motor, 0U);
    TB6612_WritePin(motor_config->in1_port, motor_config->in1_pin, true);
    TB6612_WritePin(motor_config->in2_port, motor_config->in2_pin, true);
    handle->mode[motor] = TB6612_MODE_BRAKE;
    TB6612_WritePwm(handle, motor, 100U);

    return TB6612_STATUS_OK;
}

TB6612_StatusTypeDef TB6612_StopAll(TB6612_HandleTypeDef *handle,
                                     TB6612_StopModeTypeDef stop_mode)
{
    TB6612_StatusTypeDef status;

    if ((stop_mode != TB6612_STOP_COAST) &&
        (stop_mode != TB6612_STOP_BRAKE))
    {
        return TB6612_STATUS_ERROR_PARAM;
    }

    status = (stop_mode == TB6612_STOP_BRAKE)
                 ? TB6612_Brake(handle, TB6612_MOTOR_A)
                 : TB6612_Coast(handle, TB6612_MOTOR_A);
    if (status != TB6612_STATUS_OK)
    {
        return status;
    }

    return (stop_mode == TB6612_STOP_BRAKE)
               ? TB6612_Brake(handle, TB6612_MOTOR_B)
               : TB6612_Coast(handle, TB6612_MOTOR_B);
}

uint8_t TB6612_GetDuty(const TB6612_HandleTypeDef *handle,
                        TB6612_MotorTypeDef motor)
{
    if ((TB6612_CheckHandle(handle) != TB6612_STATUS_OK) ||
        !TB6612_IsValidMotor(motor))
    {
        return 0U;
    }

    return handle->duty_percent[motor];
}

TB6612_ModeTypeDef TB6612_GetMode(const TB6612_HandleTypeDef *handle,
                                   TB6612_MotorTypeDef motor)
{
    if ((TB6612_CheckHandle(handle) != TB6612_STATUS_OK) ||
        !TB6612_IsValidMotor(motor))
    {
        return TB6612_MODE_COAST;
    }

    return handle->mode[motor];
}
