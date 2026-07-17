#include "angle_math.h"
#include <math.h>

float Angle_Wrap180(float angle_deg)
{
    float value = fmodf(angle_deg + 180.0f, 360.0f);
    if (value < 0.0f) value += 360.0f;
    return value - 180.0f;
}

float Angle_Wrap360(float angle_deg)
{
    float value = fmodf(angle_deg, 360.0f);
    return value < 0.0f ? value + 360.0f : value;
}

float Angle_ShortestError(float target_deg, float current_deg)
{
    return Angle_Wrap180(target_deg - current_deg);
}

float Angle_Unwrap(float previous_unwrapped_deg, float new_wrapped_deg)
{
    float previous_wrapped = Angle_Wrap180(previous_unwrapped_deg);
    return previous_unwrapped_deg + Angle_ShortestError(new_wrapped_deg, previous_wrapped);
}
