#include "five_speed_test.h"

static float Test_Abs(float value) { return value < 0.0f ? -value : value; }

bool FiveSpeedTest_Init(FiveSpeedTest_Handle *h, float limit, uint32_t minimum_samples)
{
    if (h == 0 || limit <= 0.0f || minimum_samples == 0U) return false;
    h->error_limit_percent = limit;
    h->minimum_samples = minimum_samples;
    h->initialized = true;
    FiveSpeedTest_Reset(h);
    return true;
}

void FiveSpeedTest_Reset(FiveSpeedTest_Handle *h)
{
    uint32_t i;
    if (h == 0) return;
    for (i = 0U; i < FIVE_SPEED_TEST_LEVELS; ++i) {
        h->result[i].target_speed_mps = 0.0f;
        h->result[i].mean_speed_mps = 0.0f;
        h->result[i].mean_abs_error_percent = 0.0f;
        h->result[i].max_abs_error_percent = 0.0f;
        h->result[i].min_speed_mps = 0.0f;
        h->result[i].max_speed_mps = 0.0f;
        h->result[i].sample_count = 0U;
        h->result[i].completed = false;
        h->result[i].passed = false;
    }
    h->active_level = 0U;
    h->speed_sum = h->error_sum = 0.0f;
    h->sampling = false;
}

bool FiveSpeedTest_Start(FiveSpeedTest_Handle *h, uint8_t level, float target)
{
    FiveSpeedTest_Result *r;
    if (h == 0 || !h->initialized || h->sampling || level < 1U || level > 5U ||
        Test_Abs(target) < 0.001f) return false;
    r = &h->result[level - 1U];
    r->target_speed_mps = target;
    r->mean_speed_mps = r->mean_abs_error_percent = r->max_abs_error_percent = 0.0f;
    r->min_speed_mps = r->max_speed_mps = 0.0f;
    r->sample_count = 0U;
    r->completed = r->passed = false;
    h->active_level = level;
    h->speed_sum = h->error_sum = 0.0f;
    h->sampling = true;
    return true;
}

bool FiveSpeedTest_AddSample(FiveSpeedTest_Handle *h, float current)
{
    FiveSpeedTest_Result *r;
    float error;
    if (h == 0 || !h->initialized || !h->sampling) return false;
    r = &h->result[h->active_level - 1U];
    error = Test_Abs(current - r->target_speed_mps) /
            Test_Abs(r->target_speed_mps) * 100.0f;
    if (r->sample_count == 0U) r->min_speed_mps = r->max_speed_mps = current;
    else {
        if (current < r->min_speed_mps) r->min_speed_mps = current;
        if (current > r->max_speed_mps) r->max_speed_mps = current;
    }
    if (error > r->max_abs_error_percent) r->max_abs_error_percent = error;
    h->speed_sum += current;
    h->error_sum += error;
    ++r->sample_count;
    return true;
}

bool FiveSpeedTest_Finish(FiveSpeedTest_Handle *h)
{
    FiveSpeedTest_Result *r;
    if (h == 0 || !h->initialized || !h->sampling) return false;
    r = &h->result[h->active_level - 1U];
    h->sampling = false;
    if (r->sample_count == 0U) return false;
    r->mean_speed_mps = h->speed_sum / (float)r->sample_count;
    r->mean_abs_error_percent = h->error_sum / (float)r->sample_count;
    r->completed = true;
    r->passed = r->sample_count >= h->minimum_samples &&
                r->max_abs_error_percent <= h->error_limit_percent;
    return true;
}

const FiveSpeedTest_Result *FiveSpeedTest_GetResult(const FiveSpeedTest_Handle *h, uint8_t level)
{
    if (h == 0 || !h->initialized || level < 1U || level > 5U) return 0;
    return &h->result[level - 1U];
}

bool FiveSpeedTest_AllPassed(const FiveSpeedTest_Handle *h)
{
    uint32_t i;
    if (h == 0 || !h->initialized || h->sampling) return false;
    for (i = 0U; i < FIVE_SPEED_TEST_LEVELS; ++i)
        if (!h->result[i].completed || !h->result[i].passed) return false;
    return true;
}
