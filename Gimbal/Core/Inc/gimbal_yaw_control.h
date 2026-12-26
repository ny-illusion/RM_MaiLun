#ifndef GIMBAL_YAW_CONTROL_H
#define GIMBAL_YAW_CONTROL_H

#include "gimbal_remote_input.h"
#include <stdbool.h>
#include <stdint.h>

int16_t gimbal_yaw_control_update(const RC_SBUS_Snapshot *remote, uint32_t elapsed_ms);  // 返回本轮偏航电压给定
bool gimbal_yaw_control_is_ready(void);  // 最近一轮反馈是否就绪，供底盘判断能否跟随或自旋
void gimbal_yaw_control_reset_integral(void);  // 双轴帧提交失败时清除速度环积分

// ===== 运行时调试观测变量（调试器 Live Watch 直接添加这些名字） =====
// 偏航速度环的状态。integral_voltage 是速度环积分，hold_yaw_deg 是回中时锁定的航向，
// holding 为真表示正在锁定航向，ready 为真表示反馈有效、允许控制。
typedef struct
{
    float integral_voltage;    // 速度环积分
    float hold_yaw_deg;        // 回中时锁定的航向
    uint32_t stopped_since_ms; // 对地角速度和电机转速开始都低于阈值的时刻
    bool holding;              // 正在锁定航向
    bool ready;                // 反馈有效、允许控制
    bool integral_hold;        // 为真：云台或底盘还在转动，摇杆回中也保留积分不清
} YawState;
extern volatile YawState yaw_state;

// 下面这些是原来函数里的局部变量，现在直接定义成全局变量。
// 单位除特别说明外都是 rpm（电机相对底盘的转速）。每轮控制先清零再使用。
extern volatile uint32_t dbg_yaw_cycle;        // 控制周期计数，每 5 ms 加 1
extern volatile float dbg_yaw_stick_rpm;       // 遥控器偏航摇杆映射出的对地目标转速
extern volatile float dbg_yaw_world_target_rpm;// 对地目标转速：有摇杆时等于摇杆值，回中时为锁定航向的修正
extern volatile float dbg_yaw_measured_rpm;    // 陀螺仪测得的云台对地转速
extern volatile float dbg_yaw_trim_rpm;        // 对地转速残差的比例修正，已限幅
extern volatile float dbg_yaw_rel_target_rpm;  // 速度环的目标转速 = 对地目标 + 修正 - 底盘转速
extern volatile float dbg_yaw_error_rpm;       // 速度环的误差 = 目标转速 - 电机反馈转速
extern volatile int16_t dbg_yaw_voltage;       // 本轮算出的电压给定

#endif
