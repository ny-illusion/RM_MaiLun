#pragma once

// 仅用于主机 CAN 测试；固件构建使用 Core/Inc/can.h。
#include <cstdint>

enum { CAN1 = 1, CAN2 = 2, CAN_RX_FIFO0 = 0, CAN_ID_STD = 0, CAN_RTR_DATA = 0,
       CAN_FILTERMODE_IDLIST = 1, CAN_FILTERSCALE_32BIT = 1,
       CAN_FILTER_FIFO0 = 0, CAN_FILTER_ENABLE = 1 };
enum HAL_StatusTypeDef { HAL_OK, HAL_ERROR };
struct CAN_HandleTypeDef { std::uint32_t Instance; };
struct CAN_RxHeaderTypeDef { std::uint32_t StdId, IDE, RTR, DLC; };
using CAN_TxHeaderTypeDef = CAN_RxHeaderTypeDef;
struct CAN_FilterTypeDef
{
    std::uint32_t FilterIdHigh, FilterMaskIdHigh, FilterFIFOAssignment, FilterBank;
    std::uint32_t FilterMode, FilterScale, FilterActivation, SlaveStartFilterBank;
};

extern CAN_HandleTypeDef hcan1, hcan2;
extern bool bus_off;
#define __HAL_CAN_GET_FLAG(handle, flag) (bus_off)
std::uint32_t HAL_GetTick();
std::uint32_t __get_PRIMASK();
void __disable_irq();
void __set_PRIMASK(std::uint32_t);
void Error_Handler();
HAL_StatusTypeDef HAL_CAN_ConfigFilter(CAN_HandleTypeDef*, const CAN_FilterTypeDef*);
HAL_StatusTypeDef HAL_CAN_Start(CAN_HandleTypeDef*);
std::uint32_t HAL_CAN_GetRxFifoFillLevel(const CAN_HandleTypeDef*, std::uint32_t);
HAL_StatusTypeDef HAL_CAN_GetRxMessage(CAN_HandleTypeDef*, std::uint32_t, CAN_RxHeaderTypeDef*, std::uint8_t*);
extern "C" void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef*);
std::uint32_t HAL_CAN_IsTxMessagePending(const CAN_HandleTypeDef*, std::uint32_t);
HAL_StatusTypeDef HAL_CAN_AbortTxRequest(CAN_HandleTypeDef*, std::uint32_t);
HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef*, const CAN_TxHeaderTypeDef*,
                                      const std::uint8_t*, std::uint32_t*);
