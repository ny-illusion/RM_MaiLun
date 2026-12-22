#pragma once

#include <cstdint>
#include "chassis_types.hpp"
#include "robot_input.hpp"

// 底盘跟随云台
struct FollowParam_t
{
    float follow_kp{7.7913204f};             // 跟随比例系数
    float follow_max{3.8956602f};            // 跟随角速度上限，rad/s
    float follow_deadband_rad{0.17453293f};  // 跟随死区，约 10°
    float follow_taper_rad{0.070f};          // 停车时死区外的减速范围，约 4°
    std::uint32_t gimbal_timeout_ms{20U};    // 云台编码器反馈超时，ms
};

inline volatile FollowParam_t follow_param{};

float chassis_wrap_angle(float angle);

//世界方向转换
void chassis_ctrl_step(const robot_input_t* input,
                       const gimbal_feedback_t* feedback,
                       std::uint32_t now_ms,
                       chassis_command_t* command);
