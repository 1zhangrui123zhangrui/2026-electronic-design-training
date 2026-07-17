#include "car_state_machine.h"

bool CarState_Init(CarState_Handle *h, const CarState_Config *c)
{
    uint32_t i;
    if (h == 0 || c == 0 || c->minimum_zero_target_ms == 0U) return false;
    for (i = 0U; i < CAR_SPEED_LEVEL_COUNT; ++i) {
        if (c->speed_level_mps[i] <= 0.0f ||
            (i > 0U && c->speed_level_mps[i] <= c->speed_level_mps[i - 1U])) return false;
    }
    h->config = *c;
    h->state = CAR_STATE_STANDBY;
    h->fault = CAR_FAULT_NONE;
    h->speed_level = 0U;
    h->pending_direction = 0;
    h->zero_target_started_ms = 0U;
    h->initialized = true;
    return true;
}

bool CarState_Enable(CarState_Handle *h)
{
    if (h == 0 || !h->initialized || h->fault != CAR_FAULT_NONE) return false;
    if (h->state == CAR_STATE_STANDBY) h->state = CAR_STATE_READY;
    return true;
}

static bool CarState_CommandDirection(CarState_Handle *h, int8_t direction, uint32_t now_ms)
{
    if (h == 0 || !h->initialized || h->fault != CAR_FAULT_NONE ||
        h->state == CAR_STATE_STANDBY) return false;
    if (h->state == CAR_STATE_BRAKING) {
        h->pending_direction = direction;
    } else if ((direction > 0 && h->state == CAR_STATE_REVERSE) ||
        (direction < 0 && h->state == CAR_STATE_FORWARD)) {
        h->state = CAR_STATE_BRAKING;
        h->pending_direction = direction;
        h->zero_target_started_ms = now_ms;
    } else {
        h->state = direction > 0 ? CAR_STATE_FORWARD : CAR_STATE_REVERSE;
        h->pending_direction = 0;
    }
    return true;
}

bool CarState_CommandForward(CarState_Handle *h, uint32_t now_ms)
{
    return CarState_CommandDirection(h, 1, now_ms);
}

bool CarState_CommandReverse(CarState_Handle *h, uint32_t now_ms)
{
    return CarState_CommandDirection(h, -1, now_ms);
}

bool CarState_CommandStop(CarState_Handle *h, uint32_t now_ms)
{
    if (h == 0 || !h->initialized || h->fault != CAR_FAULT_NONE) return false;
    if (h->state == CAR_STATE_BRAKING) {
        h->pending_direction = 0;
    } else if (h->state == CAR_STATE_FORWARD || h->state == CAR_STATE_REVERSE) {
        h->state = CAR_STATE_BRAKING;
        h->zero_target_started_ms = now_ms;
    } else if (h->state != CAR_STATE_STANDBY) {
        h->state = CAR_STATE_READY;
    }
    h->pending_direction = 0;
    return true;
}

bool CarState_SetSpeedLevel(CarState_Handle *h, uint8_t level)
{
    if (h == 0 || !h->initialized || level < 1U || level > 5U) return false;
    h->speed_level = (uint8_t)(level - 1U);
    return true;
}

void CarState_Update(CarState_Handle *h, uint32_t now_ms)
{
    if (h == 0 || !h->initialized || h->state != CAR_STATE_BRAKING) return;
    if ((uint32_t)(now_ms - h->zero_target_started_ms) >= h->config.minimum_zero_target_ms) {
        if (h->pending_direction > 0) h->state = CAR_STATE_FORWARD;
        else if (h->pending_direction < 0) h->state = CAR_STATE_REVERSE;
        else h->state = CAR_STATE_READY;
        h->pending_direction = 0;
    }
}

void CarState_SetFault(CarState_Handle *h, Car_Fault fault)
{
    if (h == 0 || !h->initialized || fault == CAR_FAULT_NONE) return;
    h->fault = fault;
    h->state = CAR_STATE_FAULT;
    h->pending_direction = 0;
}

bool CarState_ClearFault(CarState_Handle *h)
{
    if (h == 0 || !h->initialized || h->state != CAR_STATE_FAULT) return false;
    h->fault = CAR_FAULT_NONE;
    h->state = CAR_STATE_STANDBY;
    return true;
}

float CarState_GetTargetSpeed(const CarState_Handle *h)
{
    if (h == 0 || !h->initialized) return 0.0f;
    if (h->state == CAR_STATE_FORWARD) return h->config.speed_level_mps[h->speed_level];
    if (h->state == CAR_STATE_REVERSE) return -h->config.speed_level_mps[h->speed_level];
    return 0.0f;
}

bool CarState_IsStopping(const CarState_Handle *h)
{
    return h != 0 && h->initialized &&
           (h->state == CAR_STATE_BRAKING || h->state == CAR_STATE_FAULT);
}
