#ifndef MOTOR_CAN_HPP
#define MOTOR_CAN_HPP

#include "chassis_mix.hpp"
#include <cstdint>

namespace chassis::motor_can
{
constexpr std::uint32_t kFirstFeedbackId = 0x201U;
constexpr std::uint32_t kLastFeedbackId = 0x204U;

// CAN2 中断入口。调用方已检查标准数据帧和 DLC。
void receive(std::uint32_t id, const std::uint8_t (&data)[8]) noexcept;

// 以下两个接口均由同一个控制任务调用。update_1ms 成功仅表示帧已提交给邮箱。
[[nodiscard]] bool update_1ms(const MotorTargets& targets) noexcept;
[[nodiscard]] std::uint32_t consecutive_tx_failures() noexcept;
} // namespace chassis::motor_can

#endif
