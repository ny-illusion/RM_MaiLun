#ifndef GIMBAL_YAW_CONTROL_H
#define GIMBAL_YAW_CONTROL_H

#include "gimbal_remote_input.h"

int16_t gimbal_yaw_control_update(const RC_SBUS_Snapshot *remote, uint32_t elapsed_ms);  // 返回本轮偏航电压给定
bool gimbal_yaw_control_is_ready(void);  // 最近一轮反馈是否就绪，供底盘判断能否跟随或自旋
void gimbal_yaw_control_remote_queued(const RC_SBUS_Snapshot *remote, uint32_t now_ms);
void gimbal_yaw_control_reset_integral(void);  // 双轴帧提交失败时清除速度环积分

#endif
