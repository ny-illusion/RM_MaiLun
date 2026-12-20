#include "chassis_motor.hpp"
#include <algorithm>
#include <cmath>

namespace chassis
{
namespace
{
// 沿用旧底盘转子 RPM 速度环的增益和电流指令限幅。
constexpr float kKp = 5.0f;
constexpr float kKi = 20.0f;
constexpr float kIntegralLimit = 8000.0f;
constexpr float kCurrentLimit = 4000.0f;
constexpr std::uint32_t kFeedbackTimeoutMs = 20U;  // 待按实车反馈周期确认
} // namespace

MotorCurrents MotorSpeedLoop::step(const MotorTargets& targets,
                                   const MotorFeedback& feedback,
                                   std::uint32_t now_ms, float dt_s) noexcept
{
    if (!targets.enabled || !std::isfinite(dt_s) || dt_s <= 0.0f)
    {
        reset();
        return {};
    }

    bool stopping = true;
    for (std::size_t i = 0; i < feedback.size(); ++i)
    {
        const auto& sample = feedback[i];
        if (!sample.valid || now_ms - sample.last_update_ms > kFeedbackTimeoutMs ||
            !std::isfinite(targets.rpm[i]))
        {
            reset();
            return {};
        }
        if (targets.rpm[i] != 0.0f)
        {
            stopping = false;
        }
    }

    // 整车停车只保留比例制动。斜行时单轮目标为零仍执行 PI。
    if (stopping)
    {
        reset();
    }

    MotorCurrents currents{};
    for (std::size_t i = 0; i < currents.size(); ++i)
    {
        const float error = targets.rpm[i] - feedback[i].rpm;
        const float p = kKp * error;
        float& integral = integral_[i];
        const float output = p + integral;

        // 饱和时只允许能使输出退出饱和的积分方向。
        const bool windup = (output >= kCurrentLimit && error > 0.0f) ||
                            (output <= -kCurrentLimit && error < 0.0f);
        if (!stopping && !windup)
        {
            integral = std::clamp(integral + kKi * error * dt_s,
                                  -kIntegralLimit, kIntegralLimit);
        }
        currents[i] = static_cast<std::int16_t>(
            std::clamp(p + integral, -kCurrentLimit, kCurrentLimit));
    }
    return currents;
}
} // namespace chassis
