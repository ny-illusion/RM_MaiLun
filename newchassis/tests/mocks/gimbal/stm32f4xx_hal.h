#pragma once

// 仅用于把原 Gimbal 的 C 模块与底盘 C++ 模块放进同一个 PC 测试进程。
#include <stdint.h>
#define hcan1 peer_hcan1
#define hcan2 peer_hcan2
#define HAL_CAN_RxFifo0MsgPendingCallback peer_rx
typedef enum { HAL_OK, HAL_ERROR } HAL_StatusTypeDef;
enum { USART3 = 3, CAN_RX_FIFO0 = 0, CAN_ID_STD = 0, CAN_RTR_DATA = 0,
       CAN_FILTERMODE_IDLIST = 1, CAN_FILTERSCALE_32BIT = 1,
       CAN_FILTER_FIFO0 = 0, CAN_FILTER_ENABLE = 1, CAN_IT_RX_FIFO0_MSG_PENDING = 2 };
typedef struct { int Instance; } UART_HandleTypeDef;
typedef struct { struct { uint32_t TIR; } sTxMailBox[3]; } CAN_TypeDef;
extern CAN_TypeDef peer_can, peer_can2;
#define CAN1 (&peer_can)
#define CAN2 (&peer_can2)
#define POSITION_VAL(value) __builtin_ctz(value)
typedef struct { CAN_TypeDef* Instance; } CAN_HandleTypeDef;
typedef struct { uint32_t StdId, IDE, RTR, DLC; } CAN_RxHeaderTypeDef;
typedef CAN_RxHeaderTypeDef CAN_TxHeaderTypeDef;
typedef struct {
    uint32_t FilterBank, SlaveStartFilterBank, FilterMode, FilterScale;
    uint32_t FilterIdHigh, FilterIdLow, FilterMaskIdHigh, FilterMaskIdLow;
    uint32_t FilterFIFOAssignment, FilterActivation;
} CAN_FilterTypeDef;

uint32_t HAL_GetTick(void);
static inline uint32_t __get_PRIMASK(void) { return 0; }
static inline void __disable_irq(void) {}
static inline void __set_PRIMASK(uint32_t mask) { (void)mask; }
void HAL_UART_Receive_IT(UART_HandleTypeDef*, uint8_t*, uint16_t);
void HAL_UART_RxCpltCallback(UART_HandleTypeDef*);
HAL_StatusTypeDef HAL_CAN_ConfigFilter(CAN_HandleTypeDef*, const CAN_FilterTypeDef*);
HAL_StatusTypeDef HAL_CAN_Start(CAN_HandleTypeDef*);
HAL_StatusTypeDef HAL_CAN_ActivateNotification(CAN_HandleTypeDef*, uint32_t);
HAL_StatusTypeDef HAL_CAN_GetRxMessage(CAN_HandleTypeDef*, uint32_t, CAN_RxHeaderTypeDef*, uint8_t*);
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef*);
uint32_t HAL_CAN_IsTxMessagePending(CAN_HandleTypeDef*, uint32_t);
void HAL_CAN_AbortTxRequest(CAN_HandleTypeDef*, uint32_t);
uint32_t HAL_CAN_GetTxMailboxesFreeLevel(CAN_HandleTypeDef*);
HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef*, const CAN_TxHeaderTypeDef*,
                                      const uint8_t*, uint32_t*);
