#pragma once

#include <cstdint>
#include "chassis_types.hpp"
#include "robot_input.hpp"

// 底盘跟随云台
struct FollowParam_t
{
    float follow_kp{35.0f};             // 跟随比例系数
    float follow_kd{0.8f};                  // 跟随微分阻尼，按实测调整
    float follow_max{7.0f};            // 跟随角速度上限，rad/s
    float follow_deadband_rad{0.05235988f};  // 跟随死区，约 3°
    float follow_taper_rad{0.040f};          // 停车时死区外的减速范围，约 4°
    std::uint32_t gimbal_timeout_ms{20U};    // 云台编码器反馈超时，ms
};

inline volatile FollowParam_t follow_param{};

float chassis_wrap_angle(float angle);

//世界方向转换
void chassis_ctrl_step(const robot_input_t* input,
                       const gimbal_feedback_t* feedback,
                       std::uint32_t now_ms,
                       chassis_command_t* command);