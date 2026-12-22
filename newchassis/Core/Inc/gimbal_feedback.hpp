#pragma once

#include "chassis_types.hpp"

void gimbal_feedback_set(float yaw_rel_rad);
void gimbal_feedback_get(gimbal_feedback_t* out);
