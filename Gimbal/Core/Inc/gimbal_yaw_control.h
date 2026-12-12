#ifndef GIMBAL_YAW_CONTROL_H
#define GIMBAL_YAW_CONTROL_H

#include "gimbal_remote_input.h"

// 返回最近一个速度环周期的反馈就绪状态，供底盘判断能否跟随或自旋。
bool gimbal_yaw_control_update(const RC_SBUS_Snapshot *remote, uint32_t now_ms);

#endif
