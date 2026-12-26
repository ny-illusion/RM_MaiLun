#include "motor_can.hpp"
#include "chassis_motor.hpp"
#include "chassis_debug.hpp"
#include "can.h"

static_assert(MOTOR_COUNT == 4, "一帧 CAN 电流指令固定包含四个电机");
static_assert(MOTOR_CAN_LAST_ID == MOTOR_CAN_FIRST_ID + MOTOR_COUNT - 1U,
              "电机反馈 ID 必须连续且数量与电机数一致");

volatile MotorFeedback_t motor_feedback[MOTOR_COUNT]{};
MotorSpeedLoop chassis_speed_loop;
static uint32_t tx_failures{};
static uint32_t last_mailbox{};
static bool last_if_cancel{};

// 中断会更新 samples，复制期间保持四个电机的反馈一致。
static void snapshot(MotorFeedback_t out[MOTOR_COUNT])
{
    const uint32_t saved = __get_PRIMASK();
    __disable_irq();
    for (int i = 0; i < MOTOR_COUNT; ++i)
    {
        out[i].real_rpm = motor_feedback[i].real_rpm;
        out[i].last_ms = motor_feedback[i].last_ms;
        out[i].valid = motor_feedback[i].valid;
    }
    __set_PRIMASK(saved);
}

static bool submit(const int16_t currents[MOTOR_COUNT])
{
    // CAN2 由本模块独占发送。过期的非零指令申请撤销，零帧保留重发。
    if (last_mailbox != 0U && HAL_CAN_IsTxMessagePending(&hcan2, last_mailbox))
    {
        if (last_if_cancel && HAL_CAN_AbortTxRequest(&hcan2, last_mailbox) == HAL_OK)
        {
            last_if_cancel = false;
        }
        return false;
    }
    if (__HAL_CAN_GET_FLAG(&hcan2, CAN_FLAG_BOF))
    {
        return false;
    }

    CAN_TxHeaderTypeDef header{};
    header.StdId = MOTOR_CAN_CURRENT_ID;
    header.IDE = CAN_ID_STD;
    header.RTR = CAN_RTR_DATA;
    header.DLC = 8U;

    // 每个电机占两个字节，高字节在前。
    uint8_t data[8]{};
    bool has_current = false;
    for (int i = 0; i < MOTOR_COUNT; ++i)
    {
        const uint16_t bits = static_cast<uint16_t>(currents[i]);
        data[2 * i] = static_cast<uint8_t>(bits >> 8);
        data[2 * i + 1] = static_cast<uint8_t>(bits);
        if (currents[i] != 0)
        {
            has_current = true;
        }
    }

    if (HAL_CAN_AddTxMessage(&hcan2, &header, data, &last_mailbox) != HAL_OK)
    {
        return false;
    }
    last_if_cancel = has_current;
    return true;
}

void motor_can_rx(uint32_t id, const uint8_t data[8])
{
    if (id < MOTOR_CAN_FIRST_ID || id > MOTOR_CAN_LAST_ID)
    {
        return;
    }
    const int raw = (static_cast<int>(data[2]) << 8) | data[3];
    const uint32_t index = id - MOTOR_CAN_FIRST_ID;
    motor_feedback[index].real_rpm = static_cast<int16_t>(raw >= 0x8000 ? raw - 0x10000 : raw);
    motor_feedback[index].last_ms = HAL_GetTick();
    motor_feedback[index].valid = true;
}

bool motor_can_update_1ms(const MotorTargets_t& targets)
{
    // 电流指令放在全局变量里，调试器可以直接看到发给电调的值。
    int16_t* const currents = chassis_motor_current;
    for (int i = 0; i < MOTOR_COUNT; ++i)
    {
        currents[i] = 0;
    }
    if (tx_failures == 0U)
    {
        MotorFeedback_t feedback[MOTOR_COUNT]{};
        snapshot(feedback);
        // 先取快照再读时钟，防止时间差因中断更新而下溢。
        chassis_speed_loop.step(targets, feedback, currents, HAL_GetTick());
    }

    // 提交失败后清积分。恢复时先提交一帧零电流，下一周期再处理新目标。
    if (!submit(currents))
    {
        chassis_speed_loop.reset();
        if (tx_failures < UINT32_MAX)
        {
            ++tx_failures;
        }
        return false;
    }
    tx_failures = 0U;
    return true;
}

uint32_t motor_can_consecutive_tx_failures()
{
    return tx_failures;
}
