#include "gyro_feedback.hpp"
#include "main.h"
#include <cmath>

static volatile gyro_feedback_t gyro_feedback;
static uint32_t sample_count{};
static float bias_sum{};
static float bias_dps{};

void gyro_feedback_update(float dps)
{
    if (!std::isfinite(dps)) return;

    if (sample_count < GYRO_BIAS_SAMPLES)
    {
        if (std::fabs(dps) > GYRO_MOTION_DPS)
        {
            sample_count = 0;
            bias_sum = 0.0f;
            return;
        }
        bias_sum += dps;
        ++sample_count;
        if (sample_count < GYRO_BIAS_SAMPLES) return;
        bias_dps = bias_sum / GYRO_BIAS_SAMPLES;
    }

    const float wz = (dps - bias_dps) * (3.14159265f / 180.0f);
    const uint32_t now_ms = HAL_GetTick();
    
    const uint32_t saved = __get_PRIMASK();
    __disable_irq();

    gyro_feedback.wz_gyro_radps = wz;
    gyro_feedback.last_update_ms = now_ms;
    gyro_feedback.valid = 1U;

    __set_PRIMASK(saved);
}

void gyro_feedback_get(gyro_feedback_t* out)
{
    const uint32_t saved = __get_PRIMASK();
    __disable_irq();

    out->wz_gyro_radps = gyro_feedback.wz_gyro_radps;
    out->last_update_ms = gyro_feedback.last_update_ms;
    out->valid = gyro_feedback.valid;

    __set_PRIMASK(saved);
}
