#include "motor_can.hpp"
#include "chassis_motor.hpp"
#include "can.h"
#include <limits>

namespace chassis::motor_can
{
namespace
{
constexpr std::uint32_t kCurrentId = 0x200U;
volatile MotorSample samples[kLastFeedbackId - kFirstFeedbackId + 1U]{};
MotorSpeedLoop speed_loop;
std::uint32_t tx_failures{};
std::uint32_t pending_mailbox{};
bool cancel_if_pending{};

MotorFeedback snapshot() noexcept
{
    MotorFeedback feedback{};
    const auto saved = __get_PRIMASK();
    __disable_irq();
    for (std::size_t i = 0; i < feedback.size(); ++i)
    {
        feedback[i].rpm = samples[i].rpm;
        feedback[i].last_update_ms = samples[i].last_update_ms;
        feedback[i].valid = samples[i].valid;
    }
    __set_PRIMASK(saved);
    return feedback;
}

std::array<std::uint8_t, 8> pack_currents(const MotorCurrents& currents) noexcept
{
    std::array<std::uint8_t, 8> data{};
    for (std::size_t i = 0; i < currents.size(); ++i)
    {
        const auto bits = static_cast<std::uint16_t>(currents[i]);
        data[2 * i] = static_cast<std::uint8_t>(bits >> 8);
        data[2 * i + 1] = static_cast<std::uint8_t>(bits);
    }
    return data;
}

bool submit(const MotorCurrents& currents) noexcept
{
    // CAN2 由本模块独占发送。过期的非零指令申请撤销，零帧保留重发。
    if (pending_mailbox != 0U && HAL_CAN_IsTxMessagePending(&hcan2, pending_mailbox))
    {
        if (cancel_if_pending && HAL_CAN_AbortTxRequest(&hcan2, pending_mailbox) == HAL_OK)
        {
            cancel_if_pending = false;
        }
        return false;
    }
    if (__HAL_CAN_GET_FLAG(&hcan2, CAN_FLAG_BOF))
    {
        return false;
    }

    CAN_TxHeaderTypeDef header{};
    header.StdId = kCurrentId;
    header.IDE = CAN_ID_STD;
    header.RTR = CAN_RTR_DATA;
    header.DLC = 8U;
    const auto data = pack_currents(currents);
    if (HAL_CAN_AddTxMessage(&hcan2, &header, data.data(), &pending_mailbox) != HAL_OK)
    {
        return false;
    }
    cancel_if_pending = currents != MotorCurrents{};
    return true;
}
} // namespace

void receive(std::uint32_t id, const std::uint8_t (&data)[8]) noexcept
{
    if (id < kFirstFeedbackId || id > kLastFeedbackId)
    {
        return;
    }
    const int raw = (static_cast<int>(data[2]) << 8) | data[3];
    auto& sample = samples[id - kFirstFeedbackId];
    sample.rpm = static_cast<std::int16_t>(raw >= 0x8000 ? raw - 0x10000 : raw);
    sample.last_update_ms = HAL_GetTick();
    sample.valid = true;
}

bool update_1ms(const MotorTargets& targets) noexcept
{
    MotorCurrents currents{};
    if (tx_failures == 0U)
    {
        const auto feedback = snapshot();
        // 先取快照再读时钟，防止时间差因中断更新而下溢。
        currents = speed_loop.step(targets, feedback, HAL_GetTick());
    }

    // 提交失败后清积分。恢复时先提交一帧零电流，下一周期再处理新目标。
    if (!submit(currents))
    {
        speed_loop.reset();
        if (tx_failures < std::numeric_limits<std::uint32_t>::max())
        {
            ++tx_failures;
        }
        return false;
    }
    tx_failures = 0U;
    return true;
}

std::uint32_t consecutive_tx_failures() noexcept
{
    return tx_failures;
}
} // namespace chassis::motor_can
