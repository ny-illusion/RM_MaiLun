#ifndef CHASSIS_MOTOR_HPP
#define CHASSIS_MOTOR_HPP

#include "chassis_mix.hpp"
#include <array>
#include <cstdint>

namespace chassis
{
struct MotorSample
{
    std::uint32_t last_update_ms{};
    std::int16_t rpm{};  // 电机转子转速，符号与 MotorTargets 一致
    bool valid{};
};

using MotorFeedback = std::array<MotorSample, 4>;
using MotorCurrents = std::array<std::int16_t, 4>;  // 电调协议的原始电流指令值

// 每个实例持有四轮的积分项，只由控制任务调用。
class MotorSpeedLoop
{
public:
    [[nodiscard]] MotorCurrents step(const MotorTargets& targets,
                                     const MotorFeedback& feedback,
                                     std::uint32_t now_ms,
                                     float dt_s = 0.001f) noexcept;
    void reset() noexcept { integral_ = {}; }

private:
    std::array<float, 4> integral_{};
};
} // namespace chassis

#endif
