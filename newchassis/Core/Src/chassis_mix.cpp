#include "chassis_mix.hpp"
#include <algorithm>
#include <cmath>

const float kTwoPi = 6.28318530718f;
const float kMountSign[MOTOR_COUNT] = {+1.0f, -1.0f, -1.0f, +1.0f};

static bool positive_finite(float value)
{
    return std::isfinite(value) && value > 0.0f;
}

Mailunsolve::Mailunsolve(const MailunConfig_t& config)
{
    if (!positive_finite(config.wheel_r) ||
        !positive_finite(config.wheelbase_half) ||
        !positive_finite(config.wheel_half) ||
        !positive_finite(config.gear_ratio) ||
        !positive_finite(config.motor_rpm_max))
    {
        return;
    }

    // 只在初始化时换算。无效配置保留零上限，禁止输出。
    const float arm = config.wheelbase_half + config.wheel_half;
    const float rpm_per_mps = (60.0f / kTwoPi) * (config.gear_ratio / config.wheel_r);
    if (!positive_finite(arm) || !positive_finite(rpm_per_mps))
    {
        return;
    }
    chassis_arm = arm;
    mps_rpm = rpm_per_mps;
    motor_rpm_max = config.motor_rpm_max;
}

void Mailunsolve::solve(const chassis_command_t& command, MotorTargets_t& targets)
{
    // 每次先清零，失能或输入无效时不保留上一次的转速。
    targets = {};
    if (motor_rpm_max == 0.0f || command.mode == CHASSIS_NULL ||
        !std::isfinite(command.vx_mps) || !std::isfinite(command.vy_mps) ||
        !std::isfinite(command.wz_radps))
    {
        return;
    }

    const float vx = command.vx_mps;
    const float vy = command.vy_mps;
    const float turn = chassis_arm * command.wz_radps;
    const float wheel_mps[MOTOR_COUNT] = {
        vx - vy - turn,  // 左前
        vx + vy + turn,  // 右前
        vx - vy + turn,  // 右后
        vx + vy - turn,  // 左后
    };

    float peak = 0.0f;
    for (int i = 0; i < MOTOR_COUNT; ++i)
    {
        const float rpm = wheel_mps[i] * mps_rpm * kMountSign[i];
        if (!std::isfinite(rpm))
        {
            targets = {};
            return;
        }
        targets.rpm[i] = rpm;
        peak = std::max(peak, std::fabs(rpm));
    }

    // 同比缩放保留平移和旋转的比例。先归一化，保证峰值不超过上限。
    if (peak > motor_rpm_max)
    {
        for (int i = 0; i < MOTOR_COUNT; ++i)
        {
            targets.rpm[i] = (targets.rpm[i] / peak) * motor_rpm_max;
        }
    }
    targets.enabled = true;
}
