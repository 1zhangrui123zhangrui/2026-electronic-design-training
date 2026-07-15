#ifndef DUAL_ENCODER_H
#define DUAL_ENCODER_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f4xx_hal.h"
#include <stdbool.h>
#include <stdint.h>

typedef enum { ENCODER_LEFT = 0, ENCODER_RIGHT = 1 } Encoder_Id;
typedef enum { ENCODER_OK = 0, ENCODER_ERROR_NULL, ENCODER_ERROR_PARAM, ENCODER_ERROR_HAL } Encoder_Status;

typedef struct {
    TIM_HandleTypeDef *timer;
    bool reverse;
} Encoder_ChannelConfig;

typedef struct {
    Encoder_ChannelConfig channel[2];
    uint16_t previous[2];
    int32_t delta[2];
    int64_t total[2];
    bool initialized;
} DualEncoder_Handle;

Encoder_Status DualEncoder_Init(DualEncoder_Handle *handle,
                                const Encoder_ChannelConfig *left,
                                const Encoder_ChannelConfig *right);
Encoder_Status DualEncoder_DeInit(DualEncoder_Handle *handle);
Encoder_Status DualEncoder_Update(DualEncoder_Handle *handle);
Encoder_Status DualEncoder_Reset(DualEncoder_Handle *handle);
int32_t DualEncoder_GetDelta(const DualEncoder_Handle *handle, Encoder_Id id);
int64_t DualEncoder_GetTotal(const DualEncoder_Handle *handle, Encoder_Id id);

#ifdef __cplusplus
}
#endif
#endif
