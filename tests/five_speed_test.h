#ifndef FIVE_SPEED_TEST_H
#define FIVE_SPEED_TEST_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stdint.h>

#define FIVE_SPEED_TEST_LEVELS 5U

typedef struct {
    float target_speed_mps;
    float mean_speed_mps;
    float mean_abs_error_percent;
    float max_abs_error_percent;
    float min_speed_mps;
    float max_speed_mps;
    uint32_t sample_count;
    bool completed;
    bool passed;
} FiveSpeedTest_Result;

typedef struct {
    FiveSpeedTest_Result result[FIVE_SPEED_TEST_LEVELS];
    float error_limit_percent;
    uint32_t minimum_samples;
    uint8_t active_level;
    float speed_sum;
    float error_sum;
    bool sampling;
    bool initialized;
} FiveSpeedTest_Handle;

bool FiveSpeedTest_Init(FiveSpeedTest_Handle *handle, float error_limit_percent,
                        uint32_t minimum_samples);
bool FiveSpeedTest_Start(FiveSpeedTest_Handle *handle, uint8_t level_1_to_5,
                         float target_speed_mps);
bool FiveSpeedTest_AddSample(FiveSpeedTest_Handle *handle, float current_speed_mps);
bool FiveSpeedTest_Finish(FiveSpeedTest_Handle *handle);
void FiveSpeedTest_Reset(FiveSpeedTest_Handle *handle);
const FiveSpeedTest_Result *FiveSpeedTest_GetResult(const FiveSpeedTest_Handle *handle,
                                                    uint8_t level_1_to_5);
bool FiveSpeedTest_AllPassed(const FiveSpeedTest_Handle *handle);

#ifdef __cplusplus
}
#endif
#endif
