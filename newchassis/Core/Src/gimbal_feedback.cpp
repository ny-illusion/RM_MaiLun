#include "gimbal_feedback.h"

extern "C" {
#include "main.h"
}
#include <math.h>

static volatile gimbal_feedback_t gimbal_feedback;

void gimbal_feedback_set(float yaw_rel_rad)
{
    uint32_t saved_primask = __get_PRIMASK();
    __disable_irq();
    gimbal_feedback.yaw_rel_rad = yaw_rel_rad;
    gimbal_feedback.last_update_ms = HAL_GetTick();
    gimbal_feedback.valid = (uint8_t)isfinite(yaw_rel_rad);
    __set_PRIMASK(saved_primask);
}

void gimbal_feedback_get(gimbal_feedback_t *out)
{
    uint32_t saved_primask = __get_PRIMASK();
    __disable_irq();
    out->yaw_rel_rad = gimbal_feedback.yaw_rel_rad;
    out->last_update_ms = gimbal_feedback.last_update_ms;
    out->valid = gimbal_feedback.valid;
    __set_PRIMASK(saved_primask);
}
