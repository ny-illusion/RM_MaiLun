#include "chassis_mix.hpp"
#include <algorithm>
#include <cmath>

namespace chassis
{
namespace
{
constexpr float kTwoPi = 6.28318530718f;
constexpr std::array<float, 4> kMountSign{+1.0f, -1.0f, -1.0f, +1.0f};

bool positive_finite(float value) noexcept
{
    return std::isfinite(value) && value > 0.0f;
}
} // namespace

MecanumMixer::MecanumMixer(const MecanumConfig& config) noexcept
{
    if (!positive_finite(config.wheel_radius_m) ||
        !positive_finite(config.half_wheelbase_m) ||
        !positive_finite(config.half_track_m) ||
        !positive_finite(config.gear_ratio) ||
        !positive_finite(config.max_motor_rpm))
    {
        return;
    }

    // 只在初始化时换算。无效配置保留零上限，禁止输出。
    const float arm = config.half_wheelbase_m + config.half_track_m;
    const float rpm_per_mps = (60.0f / kTwoPi) * (config.gear_ratio / config.wheel_radius_m);
    if (!positive_finite(arm) || !positive_finite(rpm_per_mps))
    {
        return;
    }
    yaw_arm_m_ = arm;
    motor_rpm_per_mps_ = rpm_per_mps;
    max_motor_rpm_ = config.max_motor_rpm;
}

MotorTargets MecanumMixer::mix(const chassis_command_t& command) const noexcept
{
    if (max_motor_rpm_ == 0.0f || command.mode == CHASSIS_NULL ||
        !std::isfinite(command.vx_mps) || !std::isfinite(command.vy_mps) ||
        !std::isfinite(command.wz_radps))
    {
        return {};
    }

    const float vx = command.vx_mps;
    const float vy = command.vy_mps;
    const float turn = yaw_arm_m_ * command.wz_radps;
    const std::array<float, 4> wheel_mps{
        vx - vy - turn,  // 左前
        vx + vy + turn,  // 右前
        vx - vy + turn,  // 右后
        vx + vy - turn,  // 左后
    };

    MotorTargets targets{};
    float peak = 0.0f;
    for (std::size_t i = 0; i < wheel_mps.size(); ++i)
    {
        const float rpm = wheel_mps[i] * motor_rpm_per_mps_ * kMountSign[i];
        if (!std::isfinite(rpm))
        {
            return {};
        }
        targets.rpm[i] = rpm;
        peak = std::max(peak, std::fabs(rpm));
    }

    // 同比缩放保留平移和旋转的比例。先归一化，保证峰值不超过上限。
    if (peak > max_motor_rpm_)
    {
        for (float& rpm : targets.rpm)
        {
            rpm = (rpm / peak) * max_motor_rpm_;
        }
    }
    targets.enabled = true;
    return targets;
}
} // namespace chassis
