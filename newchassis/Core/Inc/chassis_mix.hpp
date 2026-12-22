#pragma once

#include "chassis_types.hpp"

// 四个轮子按左前、右前、右后、左后排列，对应 CAN ID 0x201～0x204。
#define MOTOR_COUNT 4

struct MailunConfig_t
{
    float wheel_r{};    // 车轮有效半径
    float wheelbase_half{};  // 前后轮轴距的一半
    float wheel_half{};      // 左右轮距的一半
    float gear_ratio{};        // 电机转子转速 / 车轮转速
    float motor_rpm_max{};     // 单个电机转子的转速上限
};

struct MotorTargets_t
{
    float rpm[MOTOR_COUNT]{};  // 电机目标转速，已计入安装方向。
    bool enabled{};  // false 时速度环应停用，区别于使能下的零速目标。
};

class Mailunsolve
{
public:
    Mailunsolve(const MailunConfig_t& config);

    // 输入已在底盘坐标系中，前、左、逆时针为正。
    void solve(const chassis_command_t& command, MotorTargets_t& targets);

private:
    float chassis_arm{};
    float mps_rpm{};
    float motor_rpm_max{};
};
