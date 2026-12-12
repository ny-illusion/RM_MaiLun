#ifndef GIMBAL_YAW_CONTROL_H
#define GIMBAL_YAW_CONTROL_H

#include "gimbal_remote_input.h"

void gimbal_yaw_control_update(const RC_SBUS_Snapshot *remote, uint32_t now_ms);

#endif
