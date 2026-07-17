#ifndef ANGLE_MATH_H
#define ANGLE_MATH_H

#ifdef __cplusplus
extern "C" {
#endif

float Angle_Wrap180(float angle_deg);
float Angle_Wrap360(float angle_deg);
float Angle_ShortestError(float target_deg, float current_deg);
float Angle_Unwrap(float previous_unwrapped_deg, float new_wrapped_deg);

#ifdef __cplusplus
}
#endif
#endif
