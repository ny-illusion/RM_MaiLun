#include "gyro_can.hpp"
#include "can.h"
#include <algorithm>
#include <cmath>

bool gyro_can_send(const gyro_feedback_t& gyro)
{
    // 本模块是当前底盘 CAN1 唯一的发送方。
    static uint32_t mailbox{};
    static uint32_t last_sample_ms{};
    const uint32_t age_ms = HAL_GetTick() - gyro.last_update_ms;
    if (mailbox != 0U && gyro.last_update_ms == last_sample_ms &&
        age_ms < GYRO_CAN_MAX_AGE_MS)
    {
        return false;
    }

    // 撤销请求是异步的，下一次调用再检查邮箱，避免新旧帧同时排队。
    if (mailbox != 0U && HAL_CAN_IsTxMessagePending(&hcan1, mailbox))
    {
        HAL_CAN_AbortTxRequest(&hcan1, mailbox);
        return false;
    }

    if (!gyro.valid || age_ms >= GYRO_CAN_MAX_AGE_MS ||
        !std::isfinite(gyro.wz_gyro_radps) || __HAL_CAN_GET_FLAG(&hcan1, CAN_FLAG_BOF))
    {
        return false;
    }

    // 旧云台以 0.02 rpm 为单位，接收带符号的 16 位大端数。
    const float rpm = gyro.wz_gyro_radps * (60.0f / 6.28318530718f);
    const float scaled = std::clamp(rpm * 50.0f, -32768.0f, 32767.0f);
    const int16_t raw = static_cast<int16_t>(std::round(scaled));
    const uint16_t bits = static_cast<uint16_t>(raw);
    // STM32F4 HAL 会读取完整的 8 字节缓冲区，实际只发送前两个字节。
    uint8_t data[8] = {static_cast<uint8_t>(bits >> 8), static_cast<uint8_t>(bits)};
    CAN_TxHeaderTypeDef header{};
    header.StdId = GYRO_CAN_ID;
    header.IDE = CAN_ID_STD;
    header.RTR = CAN_RTR_DATA;
    header.DLC = 2U;

    if (HAL_CAN_AddTxMessage(&hcan1, &header, data, &mailbox) != HAL_OK)
    {
        return false;
    }
    last_sample_ms = gyro.last_update_ms;
    return true;
}
