#include "can_bus.hpp"

#include "can.h"
#include "dbus_snapshot.hpp"
#include "dbus_unpack.hpp"
#include "gimbal_feedback.hpp"
#include "motor_can.hpp"
#include <cstdint>

#define YAW_ENCODER_COUNTS 8192U
#define YAW_ENCODER_ZERO 3000

#define YAW_FEEDBACK_CAN_ID 0x20AU
#define CAN2_FIRST_FILTER_BANK 14U

static HAL_StatusTypeDef can_bus_config_rx_pair(CAN_HandleTypeDef* hcan,
                                                std::uint32_t bank,
                                                std::uint32_t first_id,
                                                std::uint32_t second_id)
{
    CAN_FilterTypeDef filter{};
    filter.SlaveStartFilterBank = CAN2_FIRST_FILTER_BANK;
    filter.FilterBank = bank;
    filter.FilterMode = CAN_FILTERMODE_IDLIST;
    filter.FilterScale = CAN_FILTERSCALE_32BIT;
    filter.FilterIdHigh = first_id << 5U;
    filter.FilterMaskIdHigh = second_id << 5U;
    filter.FilterFIFOAssignment = CAN_FILTER_FIFO0;
    filter.FilterActivation = CAN_FILTER_ENABLE;
    return HAL_CAN_ConfigFilter(hcan, &filter);
}

void can_bus_start(void)
{
    if (can_bus_config_rx_pair(&hcan1, 0U, SBUS_CAN_ID, YAW_FEEDBACK_CAN_ID) != HAL_OK ||
        can_bus_config_rx_pair(&hcan2, CAN2_FIRST_FILTER_BANK,
                               MOTOR_CAN_FIRST_ID, MOTOR_CAN_FIRST_ID + 1U) != HAL_OK ||
        can_bus_config_rx_pair(&hcan2, CAN2_FIRST_FILTER_BANK + 1U,
                               MOTOR_CAN_LAST_ID - 1U, MOTOR_CAN_LAST_ID) != HAL_OK ||
        HAL_CAN_Start(&hcan1) != HAL_OK ||
        HAL_CAN_Start(&hcan2) != HAL_OK)
    {
        Error_Handler();
    }
}

extern "C" void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef* hcan)
{
    CAN_RxHeaderTypeDef header;
    std::uint8_t data[8];

    if (hcan->Instance != CAN1 && hcan->Instance != CAN2)
        return;

    while (HAL_CAN_GetRxFifoFillLevel(hcan, CAN_RX_FIFO0) > 0U)
    {
        if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &header, data) != HAL_OK)
            break;
        if (header.IDE != CAN_ID_STD || header.RTR != CAN_RTR_DATA || header.DLC != 8U)
            continue;

        if (hcan->Instance == CAN2)
        {
            motor_can_rx(header.StdId, data);
            continue;
        }

        if (header.StdId == SBUS_CAN_ID)
        {
            dbus_unpack_rx(data);
        }
        else if (header.StdId == YAW_FEEDBACK_CAN_ID)
        {
            const std::uint16_t raw = static_cast<std::uint16_t>(
                (static_cast<std::uint16_t>(data[0]) << 8) | data[1]);
            if (raw < YAW_ENCODER_COUNTS)
            {
                const std::int32_t delta = static_cast<std::int32_t>(raw) - YAW_ENCODER_ZERO;
                gimbal_feedback_set(static_cast<float>(delta) *
                                    (6.28318531f / static_cast<float>(YAW_ENCODER_COUNTS)));
            }
        }
    }
}
