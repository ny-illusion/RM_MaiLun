// 仅模拟云台的外设、姿态输入和调度，收发协议、SBUS 解包和 Yaw 控制直接链接旧工程。
#include "can.h"
#include "gimbal_attitude.h"
#include "gimbal_can_bus.h"
#include "gimbal_yaw_control.h"
#include <assert.h>
#include <stdlib.h>
#include <string.h>

CAN_TypeDef peer_can, peer_can2;
CAN_HandleTypeDef hcan1 = {CAN1};
CAN_HandleTypeDef hcan2 = {CAN2};
volatile GimbalAttitude gimbal_attitude;
static UART_HandleTypeDef uart = {USART3};
static uint8_t* uart_byte;
static uint32_t ms;
static bool accepts[2][2048];
static CAN_RxHeaderTypeDef rx;
static const uint8_t* rx_data;
static uint8_t* remote_data;
static bool forwarded;

uint32_t HAL_GetTick(void) { return ms; }
void Error_Handler(void) { abort(); }
void HAL_UART_Receive_IT(UART_HandleTypeDef* port, uint8_t* data, uint16_t length)
{
    assert(port == &uart && length == 1);
    uart_byte = data;
}
HAL_StatusTypeDef HAL_CAN_ConfigFilter(CAN_HandleTypeDef* bus, const CAN_FilterTypeDef* f)
{
    const bool second = bus == &hcan2;
    assert(second || bus == &hcan1);
    assert(f->SlaveStartFilterBank == 14 && f->FilterBank < 28);
    assert((f->FilterBank >= f->SlaveStartFilterBank) == second);
    assert(f->FilterMode == CAN_FILTERMODE_IDLIST && f->FilterScale == CAN_FILTERSCALE_32BIT);
    assert(f->FilterActivation == CAN_FILTER_ENABLE && f->FilterFIFOAssignment == CAN_FILTER_FIFO0);
    accepts[second][f->FilterIdHigh >> 5] = true;
    accepts[second][f->FilterMaskIdHigh >> 5] = true;
    return HAL_OK;
}
HAL_StatusTypeDef HAL_CAN_Start(CAN_HandleTypeDef* bus) { assert(bus == &hcan1 || bus == &hcan2); return HAL_OK; }
HAL_StatusTypeDef HAL_CAN_ActivateNotification(CAN_HandleTypeDef* bus, uint32_t it)
{
    assert((bus == &hcan1 || bus == &hcan2) && it == CAN_IT_RX_FIFO0_MSG_PENDING);
    return HAL_OK;
}
HAL_StatusTypeDef HAL_CAN_GetRxMessage(CAN_HandleTypeDef* bus, uint32_t fifo,
                                      CAN_RxHeaderTypeDef* h, uint8_t* data)
{
    assert(bus == &hcan1 && fifo == CAN_RX_FIFO0 && rx_data);
    *h = rx;
    memcpy(data, rx_data, rx.DLC);
    rx_data = NULL;
    return HAL_OK;
}
uint32_t HAL_CAN_IsTxMessagePending(CAN_HandleTypeDef* bus, uint32_t box)
{
    assert(bus == &hcan1 && box == 1);
    return 0;
}
void HAL_CAN_AbortTxRequest(CAN_HandleTypeDef* bus, uint32_t box) { (void)bus; (void)box; abort(); }
uint32_t HAL_CAN_GetTxMailboxesFreeLevel(CAN_HandleTypeDef* bus) { assert(bus == &hcan1); return 3; }
HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef* bus, const CAN_TxHeaderTypeDef* h,
                                      const uint8_t* data, uint32_t* box)
{
    assert(bus == &hcan1 && h->DLC == 8 && h->IDE == CAN_ID_STD && h->RTR == CAN_RTR_DATA);
    *box = 1;
    if (h->StdId == 0x2FF) return HAL_OK;
    assert(h->StdId == 0x301 && !forwarded);
    memcpy(remote_data, data, 8);
    forwarded = true;
    return HAL_OK;
}

void peer_start(void)
{
    RC_SBUS_Start(&uart);
    gimbal_can_start();
    assert(accepts[1][0x207] && !accepts[0][0x207]);
}
void peer_receive(uint32_t id, const uint8_t* data, uint32_t length)
{
    assert(id < 2048 && accepts[0][id] && length <= 8);
    rx = (CAN_RxHeaderTypeDef){id, CAN_ID_STD, CAN_RTR_DATA, length};
    rx_data = data;
    HAL_CAN_RxFifo0MsgPendingCallback(&hcan1);
    assert(!rx_data);
}
float peer_rpm(void)
{
    YawFeedback feedback;
    gimbal_can_read_yaw(&feedback);
    assert(feedback.gyro_received);
    return feedback.chassis_rpm;
}
void peer_input(uint32_t time_ms, const uint8_t* sbus)
{
    ms = time_ms;
    if (!sbus) return;
    for (int i = 0; i < 25; ++i)
    {
        *uart_byte = sbus[i];
        HAL_UART_RxCpltCallback(&uart);
    }
}
bool peer_step(uint8_t* data, bool attitude_ok)
{
    RC_SBUS_Snapshot remote;
    RC_SBUS_CopyData(&remote);
    if (ms % 5 == 0)
    {
        gimbal_attitude.valid = attitude_ok;
        gimbal_attitude.sample_ms = ms;
        const int16_t yaw = gimbal_yaw_control_update(&remote, 5);
        if (!gimbal_can_send_axis_voltages(0, yaw)) gimbal_yaw_control_reset_integral();
    }
    forwarded = false;
    remote_data = data;
    gimbal_can_forward_remote(&remote, ms, gimbal_yaw_control_is_ready());
    return forwarded;
}
