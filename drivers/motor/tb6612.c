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

    if ((config->motor[TB6612_MOTOR_A].pwm_timer !=
         config->motor[TB6612_MOTOR_B].pwm_timer) ||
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

static uint32_t TB6612_DutyToCompare(TIM_HandleTypeDef *timer,
                                      uint8_t duty_percent)
{
    uint32_t period_counts = __HAL_TIM_GET_AUTORELOAD(timer) + 1U;

    return (uint32_t)(((uint64_t)period_counts * duty_percent + 50U) / 100U);
}

static void TB6612_EnablePreload(TIM_HandleTypeDef *timer, uint32_t channel)
{
    switch (channel)
    {
    case TIM_CHANNEL_1:
        SET_BIT(timer->Instance->CCMR1, TIM_CCMR1_OC1PE);
        break;
    case TIM_CHANNEL_2:
        SET_BIT(timer->Instance->CCMR1, TIM_CCMR1_OC2PE);
        break;
    case TIM_CHANNEL_3:
        SET_BIT(timer->Instance->CCMR2, TIM_CCMR2_OC3PE);
        break;
    case TIM_CHANNEL_4:
        SET_BIT(timer->Instance->CCMR2, TIM_CCMR2_OC4PE);
        break;
    default:
        break;
    }
}

static void TB6612_WritePwmPair(TB6612_HandleTypeDef *handle,
                                 uint8_t motor_a_duty,
                                 uint8_t motor_b_duty)
{
    TIM_HandleTypeDef *timer =
        handle->config.motor[TB6612_MOTOR_A].pwm_timer;
    uint32_t saved_primask = __get_PRIMASK();
    bool timer_was_enabled;

    __disable_irq();
    timer_was_enabled = ((timer->Instance->CR1 & TIM_CR1_CEN) != 0U);
    CLEAR_BIT(timer->Instance->CR1, TIM_CR1_CEN);

    __HAL_TIM_SET_COMPARE(timer,
                          handle->config.motor[TB6612_MOTOR_A].pwm_channel,
                          TB6612_DutyToCompare(timer, motor_a_duty));
    __HAL_TIM_SET_COMPARE(timer,
                          handle->config.motor[TB6612_MOTOR_B].pwm_channel,
                          TB6612_DutyToCompare(timer, motor_b_duty));
    timer->Instance->EGR = TIM_EGR_UG;

    if (timer_was_enabled)
    {
        SET_BIT(timer->Instance->CR1, TIM_CR1_CEN);
    }
    if (saved_primask == 0U)
    {
        __enable_irq();
    }

    handle->duty_percent[TB6612_MOTOR_A] = motor_a_duty;
    handle->duty_percent[TB6612_MOTOR_B] = motor_b_duty;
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

static int16_t TB6612_GetSignedDutyInternal(
    const TB6612_HandleTypeDef *handle,
    TB6612_MotorTypeDef motor)
{
    if (handle->mode[motor] == TB6612_MODE_FORWARD)
    {
        return (int16_t)handle->duty_percent[motor];
    }
    if (handle->mode[motor] == TB6612_MODE_REVERSE)
    {
        return -(int16_t)handle->duty_percent[motor];
    }
    return 0;
}

static bool TB6612_WouldReverse(const TB6612_HandleTypeDef *handle,
                                 TB6612_MotorTypeDef motor,
                                 int16_t signed_duty)
{
    return ((handle->duty_percent[motor] > 0U) &&
            (((handle->mode[motor] == TB6612_MODE_FORWARD) &&
              (signed_duty < 0)) ||
             ((handle->mode[motor] == TB6612_MODE_REVERSE) &&
              (signed_duty > 0))));
}

static uint8_t TB6612_AbsDuty(int16_t signed_duty)
{
    return (uint8_t)((signed_duty < 0) ? -signed_duty : signed_duty);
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
    handle->wake_ready_at_ms = 0U;

    TB6612_WritePin(handle->config.standby_port,
                    handle->config.standby_pin,
                    false);

    for (i = 0U; i < TB6612_MOTOR_COUNT; ++i)
    {
        TB6612_MotorConfigTypeDef *motor = &handle->config.motor[i];

        TB6612_WritePin(motor->in1_port, motor->in1_pin, false);
        TB6612_WritePin(motor->in2_port, motor->in2_pin, false);
        TB6612_EnablePreload(motor->pwm_timer, motor->pwm_channel);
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

    (void)TB6612_StopAll(handle, TB6612_STOP_COAST);
    TB6612_WritePin(handle->config.standby_port,
                    handle->config.standby_pin,
                    true);
    handle->wake_ready_at_ms =
        HAL_GetTick() + handle->config.wake_stabilization_ms;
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

bool TB6612_IsReady(const TB6612_HandleTypeDef *handle)
{
    return ((handle != NULL) && handle->initialized && !handle->in_standby &&
            ((int32_t)(HAL_GetTick() - handle->wake_ready_at_ms) >= 0));
}

TB6612_StatusTypeDef TB6612_SetDirection(TB6612_HandleTypeDef *handle,
                                          TB6612_MotorTypeDef motor,
                                          TB6612_DirectionTypeDef direction)
{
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

    if ((handle->duty_percent[motor] > 0U) &&
        (((handle->mode[motor] == TB6612_MODE_FORWARD) &&
          (direction == TB6612_DIRECTION_REVERSE)) ||
         ((handle->mode[motor] == TB6612_MODE_REVERSE) &&
          (direction == TB6612_DIRECTION_FORWARD))))
    {
        return TB6612_STATUS_ERROR_STATE;
    }

    if ((handle->mode[motor] == TB6612_MODE_COAST) ||
        (handle->mode[motor] == TB6612_MODE_BRAKE))
    {
        status = TB6612_Coast(handle, motor);
        if (status != TB6612_STATUS_OK)
        {
            return status;
        }
    }

    TB6612_WriteDirectionPins(handle, motor, direction);
    handle->mode[motor] = (direction == TB6612_DIRECTION_FORWARD)
                              ? TB6612_MODE_FORWARD
                              : TB6612_MODE_REVERSE;
    return TB6612_STATUS_OK;
}

TB6612_StatusTypeDef TB6612_SetDuty(TB6612_HandleTypeDef *handle,
                                     TB6612_MotorTypeDef motor,
                                     uint8_t duty_percent)
{
    int16_t signed_duty;
    TB6612_StatusTypeDef status = TB6612_CheckHandle(handle);

    if (status != TB6612_STATUS_OK)
    {
        return status;
    }

    if (!TB6612_IsValidMotor(motor) || (duty_percent > 100U))
    {
        return TB6612_STATUS_ERROR_PARAM;
    }

    if (duty_percent == 0U)
    {
        return TB6612_Coast(handle, motor);
    }

    if (!TB6612_IsReady(handle) ||
        ((handle->mode[motor] != TB6612_MODE_FORWARD) &&
         (handle->mode[motor] != TB6612_MODE_REVERSE)))
    {
        return TB6612_STATUS_ERROR_STATE;
    }

    signed_duty = (handle->mode[motor] == TB6612_MODE_FORWARD)
                      ? (int16_t)duty_percent
                      : -(int16_t)duty_percent;
    return TB6612_SetSignedDuty(handle, motor, signed_duty);
}

TB6612_StatusTypeDef TB6612_Run(TB6612_HandleTypeDef *handle,
                                 TB6612_MotorTypeDef motor,
                                 TB6612_DirectionTypeDef direction,
                                 uint8_t duty_percent)
{
    int16_t signed_duty;

    if (!TB6612_IsValidMotor(motor) || (duty_percent > 100U) ||
        ((direction != TB6612_DIRECTION_FORWARD) &&
         (direction != TB6612_DIRECTION_REVERSE)))
    {
        return TB6612_STATUS_ERROR_PARAM;
    }

    if (duty_percent == 0U)
    {
        return TB6612_Coast(handle, motor);
    }

    signed_duty = (direction == TB6612_DIRECTION_FORWARD)
                      ? (int16_t)duty_percent
                      : -(int16_t)duty_percent;
    return TB6612_SetSignedDuty(handle, motor, signed_duty);
}

TB6612_StatusTypeDef TB6612_SetSignedDuty(TB6612_HandleTypeDef *handle,
                                           TB6612_MotorTypeDef motor,
                                           int16_t signed_duty_percent)
{
    int16_t motor_a_duty;
    int16_t motor_b_duty;
    TB6612_StatusTypeDef status;

    if (!TB6612_IsValidMotor(motor) ||
        (signed_duty_percent < -100) || (signed_duty_percent > 100))
    {
        return TB6612_STATUS_ERROR_PARAM;
    }

    if (handle == NULL)
    {
        return TB6612_STATUS_ERROR_NULL;
    }

    status = TB6612_CheckHandle(handle);
    if (status != TB6612_STATUS_OK)
    {
        return status;
    }

    motor_a_duty = TB6612_GetSignedDutyInternal(handle, TB6612_MOTOR_A);
    motor_b_duty = TB6612_GetSignedDutyInternal(handle, TB6612_MOTOR_B);
    if (motor == TB6612_MOTOR_A)
    {
        motor_a_duty = signed_duty_percent;
    }
    else
    {
        motor_b_duty = signed_duty_percent;
    }

    return TB6612_SetSignedDuties(handle, motor_a_duty, motor_b_duty);
}

TB6612_StatusTypeDef TB6612_SetSignedDuties(TB6612_HandleTypeDef *handle,
                                             int16_t motor_a_duty_percent,
                                             int16_t motor_b_duty_percent)
{
    int16_t requested[TB6612_MOTOR_COUNT] = {
        motor_a_duty_percent,
        motor_b_duty_percent
    };
    uint8_t temporary_duty[TB6612_MOTOR_COUNT];
    uint8_t final_duty[TB6612_MOTOR_COUNT];
    uint32_t i;
    TB6612_StatusTypeDef status = TB6612_CheckHandle(handle);

    if (status != TB6612_STATUS_OK)
    {
        return status;
    }

    if ((motor_a_duty_percent < -100) || (motor_a_duty_percent > 100) ||
        (motor_b_duty_percent < -100) || (motor_b_duty_percent > 100))
    {
        return TB6612_STATUS_ERROR_PARAM;
    }

    if (((motor_a_duty_percent != 0) || (motor_b_duty_percent != 0)) &&
        !TB6612_IsReady(handle))
    {
        return TB6612_STATUS_ERROR_STATE;
    }

    for (i = 0U; i < TB6612_MOTOR_COUNT; ++i)
    {
        if ((handle->mode[i] == TB6612_MODE_BRAKE) &&
            (requested[i] != 0))
        {
            return TB6612_STATUS_ERROR_STATE;
        }

        if (TB6612_WouldReverse(handle,
                                (TB6612_MotorTypeDef)i,
                                requested[i]))
        {
            return TB6612_STATUS_ERROR_STATE;
        }

        final_duty[i] = TB6612_AbsDuty(requested[i]);
        temporary_duty[i] = final_duty[i];
        if ((requested[i] == 0) ||
            ((handle->mode[i] != TB6612_MODE_FORWARD) &&
             (handle->mode[i] != TB6612_MODE_REVERSE)))
        {
            temporary_duty[i] = 0U;
        }
    }

    TB6612_WritePwmPair(handle,
                         temporary_duty[TB6612_MOTOR_A],
                         temporary_duty[TB6612_MOTOR_B]);

    for (i = 0U; i < TB6612_MOTOR_COUNT; ++i)
    {
        TB6612_MotorConfigTypeDef *motor = &handle->config.motor[i];

        if (requested[i] == 0)
        {
            TB6612_WritePin(motor->in1_port, motor->in1_pin, false);
            TB6612_WritePin(motor->in2_port, motor->in2_pin, false);
            handle->mode[i] = TB6612_MODE_COAST;
        }
        else
        {
            TB6612_DirectionTypeDef direction =
                (requested[i] > 0) ? TB6612_DIRECTION_FORWARD
                                   : TB6612_DIRECTION_REVERSE;
            TB6612_WriteDirectionPins(handle,
                                       (TB6612_MotorTypeDef)i,
                                       direction);
            handle->mode[i] = (direction == TB6612_DIRECTION_FORWARD)
                                  ? TB6612_MODE_FORWARD
                                  : TB6612_MODE_REVERSE;
        }
    }

    TB6612_WritePwmPair(handle,
                         final_duty[TB6612_MOTOR_A],
                         final_duty[TB6612_MOTOR_B]);
    return TB6612_STATUS_OK;
}

TB6612_StatusTypeDef TB6612_Coast(TB6612_HandleTypeDef *handle,
                                   TB6612_MotorTypeDef motor)
{
    if (!TB6612_IsValidMotor(motor))
    {
        return TB6612_STATUS_ERROR_PARAM;
    }
    return TB6612_SetSignedDuty(handle, motor, 0);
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
    if (!TB6612_IsReady(handle))
    {
        return TB6612_STATUS_ERROR_STATE;
    }

    status = TB6612_SetSignedDuty(handle, motor, 0);
    if (status != TB6612_STATUS_OK)
    {
        return status;
    }

    motor_config = &handle->config.motor[motor];
    TB6612_WritePin(motor_config->in1_port, motor_config->in1_pin, true);
    TB6612_WritePin(motor_config->in2_port, motor_config->in2_pin, true);
    handle->mode[motor] = TB6612_MODE_BRAKE;

    if (motor == TB6612_MOTOR_A)
    {
        TB6612_WritePwmPair(handle,
                             100U,
                             handle->duty_percent[TB6612_MOTOR_B]);
    }
    else
    {
        TB6612_WritePwmPair(handle,
                             handle->duty_percent[TB6612_MOTOR_A],
                             100U);
    }
    return TB6612_STATUS_OK;
}

TB6612_StatusTypeDef TB6612_StopAll(TB6612_HandleTypeDef *handle,
                                     TB6612_StopModeTypeDef stop_mode)
{
    uint32_t i;
    TB6612_StatusTypeDef status = TB6612_CheckHandle(handle);

    if (status != TB6612_STATUS_OK)
    {
        return status;
    }
    if ((stop_mode != TB6612_STOP_COAST) &&
        (stop_mode != TB6612_STOP_BRAKE))
    {
        return TB6612_STATUS_ERROR_PARAM;
    }

    TB6612_WritePwmPair(handle, 0U, 0U);
    for (i = 0U; i < TB6612_MOTOR_COUNT; ++i)
    {
        TB6612_MotorConfigTypeDef *motor = &handle->config.motor[i];
        bool brake = (stop_mode == TB6612_STOP_BRAKE);

        TB6612_WritePin(motor->in1_port, motor->in1_pin, brake);
        TB6612_WritePin(motor->in2_port, motor->in2_pin, brake);
        handle->mode[i] = brake ? TB6612_MODE_BRAKE : TB6612_MODE_COAST;
    }

    if (stop_mode == TB6612_STOP_BRAKE)
    {
        if (!TB6612_IsReady(handle))
        {
            return TB6612_STATUS_ERROR_STATE;
        }
        TB6612_WritePwmPair(handle, 100U, 100U);
    }
    return TB6612_STATUS_OK;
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
