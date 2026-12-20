/* gimbal_feedback.h */
#ifndef GIMBAL_FEEDBACK_H
#define GIMBAL_FEEDBACK_H

#include <stdint.h>
#include "chassis_types.h"

#ifdef __cplusplus
extern "C" {
#endif

void gimbal_feedback_set(float yaw_rel_rad);   
void gimbal_feedback_get(gimbal_feedback_t *out);   

#ifdef __cplusplus
}
#endif

#endif