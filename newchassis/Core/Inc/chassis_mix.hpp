#ifndef CHASSIS_MIX_HPP
#define CHASSIS_MIX_HPP

#include "chassis_types.h"
#include <array>

namespace chassis
{
struct MecanumConfig
{
    float wheel_radius_m{};    // 车轮有效半径
    float half_wheelbase_m{};  // 前后轮轴距的一半
    float half_track_m{};      // 左右轮距的一半
    float gear_ratio{};        // 电机转子转速 / 车轮转速
    float max_motor_rpm{};     // 单个电机转子的转速上限
};

struct MotorTargets
{
    // 左前、右前、右后、左后，对应 CAN 0x201～0x204，已计入安装方向。
    std::array<float, 4> rpm{};
    bool enabled{};  // false 时速度环应停用，区别于使能下的零速目标。
};

class MecanumMixer
{
public:
    explicit MecanumMixer(const MecanumConfig& config) noexcept;

    // 输入已在底盘坐标系中，前、左、逆时针为正。
    [[nodiscard]] MotorTargets mix(const chassis_command_t& command) const noexcept;

private:
    float yaw_arm_m_{};
    float motor_rpm_per_mps_{};
    float max_motor_rpm_{};
};
} // namespace chassis

#endif
