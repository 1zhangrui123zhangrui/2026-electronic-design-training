#include "dual_encoder.h"

static bool Encoder_Valid(const DualEncoder_Handle *handle, Encoder_Id id)
{
    return handle != NULL && handle->initialized &&
           (id == ENCODER_LEFT || id == ENCODER_RIGHT);
}

Encoder_Status DualEncoder_Init(DualEncoder_Handle *handle,
                                const Encoder_ChannelConfig *left,
                                const Encoder_ChannelConfig *right)
{
    if (handle == NULL || left == NULL || right == NULL) return ENCODER_ERROR_NULL;
    if (left->timer == NULL || right->timer == NULL ||
        left->timer->Instance == NULL || right->timer->Instance == NULL ||
        left->timer == right->timer) return ENCODER_ERROR_PARAM;

    handle->channel[ENCODER_LEFT] = *left;
    handle->channel[ENCODER_RIGHT] = *right;
    handle->initialized = false;

    __HAL_TIM_SET_COUNTER(left->timer, 0U);
    __HAL_TIM_SET_COUNTER(right->timer, 0U);
    if (HAL_TIM_Encoder_Start(left->timer, TIM_CHANNEL_ALL) != HAL_OK) return ENCODER_ERROR_HAL;
    if (HAL_TIM_Encoder_Start(right->timer, TIM_CHANNEL_ALL) != HAL_OK) {
        (void)HAL_TIM_Encoder_Stop(left->timer, TIM_CHANNEL_ALL);
        return ENCODER_ERROR_HAL;
    }

    handle->previous[0] = 0U;
    handle->previous[1] = 0U;
    handle->delta[0] = handle->delta[1] = 0;
    handle->total[0] = handle->total[1] = 0;
    handle->initialized = true;
    return ENCODER_OK;
}

Encoder_Status DualEncoder_DeInit(DualEncoder_Handle *handle)
{
    HAL_StatusTypeDef a, b;
    if (handle == NULL) return ENCODER_ERROR_NULL;
    if (!handle->initialized) return ENCODER_ERROR_PARAM;
    a = HAL_TIM_Encoder_Stop(handle->channel[0].timer, TIM_CHANNEL_ALL);
    b = HAL_TIM_Encoder_Stop(handle->channel[1].timer, TIM_CHANNEL_ALL);
    handle->initialized = false;
    return (a == HAL_OK && b == HAL_OK) ? ENCODER_OK : ENCODER_ERROR_HAL;
}

Encoder_Status DualEncoder_Update(DualEncoder_Handle *handle)
{
    uint32_t i;
    if (handle == NULL) return ENCODER_ERROR_NULL;
    if (!handle->initialized) return ENCODER_ERROR_PARAM;

    for (i = 0U; i < 2U; ++i) {
        uint16_t now = (uint16_t)__HAL_TIM_GET_COUNTER(handle->channel[i].timer);
        int32_t change = (int16_t)(now - handle->previous[i]);
        handle->previous[i] = now;
        if (handle->channel[i].reverse) change = -change;
        handle->delta[i] = change;
        handle->total[i] += change;
    }
    return ENCODER_OK;
}

Encoder_Status DualEncoder_Reset(DualEncoder_Handle *handle)
{
    uint32_t i;
    if (handle == NULL) return ENCODER_ERROR_NULL;
    if (!handle->initialized) return ENCODER_ERROR_PARAM;
    for (i = 0U; i < 2U; ++i) {
        __HAL_TIM_SET_COUNTER(handle->channel[i].timer, 0U);
        handle->previous[i] = 0U;
        handle->delta[i] = 0;
        handle->total[i] = 0;
    }
    return ENCODER_OK;
}

int32_t DualEncoder_GetDelta(const DualEncoder_Handle *handle, Encoder_Id id)
{
    return Encoder_Valid(handle, id) ? handle->delta[id] : 0;
}

int64_t DualEncoder_GetTotal(const DualEncoder_Handle *handle, Encoder_Id id)
{
    return Encoder_Valid(handle, id) ? handle->total[id] : 0;
}
