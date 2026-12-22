#pragma once

// 两个独立的主机测试共用这一块模拟底盘板。任务、CAN 中断和解算均使用工程源码。
#include "can_bus.hpp"
#include "app_entry.h"
#include "can.h"
#include "gyro_feedback.hpp"
#include "task.h"
#include <algorithm>
#include <cassert>
#include <cstdio>
#include <cstdlib>

CAN_HandleTypeDef hcan1{CAN1}, hcan2{CAN2};
bool bus_off;
static uint32_t now_ms = UINT32_MAX - 1001U, tick = 500, mask;
static CAN_RxHeaderTypeDef rx;
static const uint8_t* incoming;
static int currents[4], gyro_payload;
static uint8_t gyro_data[8];
static bool accepts[2][2048];
static unsigned motor_frames, gyro_frames, cycles, delay_extra;
static bool motor_sent;
static void (*between_cycles)() = nullptr;

uint32_t HAL_GetTick() { return now_ms; }
uint32_t __get_PRIMASK() { return mask; }
void __disable_irq() { mask = 1; }
void __set_PRIMASK(uint32_t saved) { mask = saved; }
void Error_Handler() { std::abort(); }
HAL_StatusTypeDef HAL_CAN_ConfigFilter(CAN_HandleTypeDef* bus, const CAN_FilterTypeDef* f)
{
    assert(f->FilterMode == CAN_FILTERMODE_IDLIST && f->FilterScale == CAN_FILTERSCALE_32BIT);
    assert(f->FilterActivation == CAN_FILTER_ENABLE && f->FilterFIFOAssignment == CAN_FILTER_FIFO0);
    assert((bus == &hcan1) == (f->FilterBank < f->SlaveStartFilterBank));
    accepts[bus == &hcan2][f->FilterIdHigh >> 5] = true;
    accepts[bus == &hcan2][f->FilterMaskIdHigh >> 5] = true;
    return HAL_OK;
}
HAL_StatusTypeDef HAL_CAN_Start(CAN_HandleTypeDef*) { return HAL_OK; }
uint32_t HAL_CAN_GetRxFifoFillLevel(const CAN_HandleTypeDef*, uint32_t) { return incoming != nullptr; }
HAL_StatusTypeDef HAL_CAN_GetRxMessage(CAN_HandleTypeDef*, uint32_t, CAN_RxHeaderTypeDef* h, uint8_t* d)
{
    *h = rx;
    std::copy_n(incoming, 8, d);
    incoming = nullptr;
    return HAL_OK;
}
uint32_t HAL_CAN_IsTxMessagePending(const CAN_HandleTypeDef*, uint32_t) { return 0; }
HAL_StatusTypeDef HAL_CAN_AbortTxRequest(CAN_HandleTypeDef*, uint32_t) { std::abort(); }
HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef* bus, const CAN_TxHeaderTypeDef* h,
                                      const uint8_t* data, uint32_t* mailbox)
{
    assert(!mask && h->IDE == CAN_ID_STD && h->RTR == CAN_RTR_DATA);
    *mailbox = 1;
    if (bus == &hcan2)
    {
        assert(!motor_sent && h->StdId == 0x200 && h->DLC == 8);
        motor_sent = true;
        ++motor_frames;
        for (int i = 0; i < 4; ++i)
        {
            const int raw = (data[2*i] << 8) | data[2*i+1];
            currents[i] = raw >= 32768 ? raw - 65536 : raw;
        }
    }
    else
    {
        assert(motor_sent && bus == &hcan1 && h->StdId == 0x303 && h->DLC == 2);
        ++gyro_frames;
        std::copy_n(data, h->DLC, gyro_data);
        gyro_payload = (data[0] << 8) | data[1];
    }
    return HAL_OK;
}

static void receive(CAN_HandleTypeDef* bus, uint32_t id, const uint8_t data[8])
{
    assert(id < 2048 && accepts[bus == &hcan2][id]);
    rx = {id, CAN_ID_STD, CAN_RTR_DATA, 8};
    incoming = data;
    HAL_CAN_RxFifo0MsgPendingCallback(bus);
    assert(!incoming);
}

static void yaw(uint16_t encoder = 3000)
{
    const uint8_t data[8] = {uint8_t(encoder >> 8), uint8_t(encoder)};
    receive(&hcan1, 0x20A, data);
}

static void motors(unsigned count = 4)
{
    const uint8_t data[8] = {0, 0, 0, 100}; // 已有 100 rpm，失能时必须零电流，不能主动刹车。
    for (unsigned i = 0; i < count; ++i) receive(&hcan2, 0x201 + i, data);
}

struct EndTask {};
TickType_t xTaskGetTickCount() { return tick; }
void vTaskDelayUntil(TickType_t* last, TickType_t period)
{
    assert(period == 1 && *last == tick && motor_sent && !mask);
    motor_sent = false;
    *last += period;
    tick += period + delay_extra;
    now_ms += period + delay_extra;
    delay_extra = 0;
    if (--cycles == 0) throw EndTask{};
    if (between_cycles) between_cycles();
}

static void run(unsigned count = 1)
{
    cycles = count;
    try { app_chassis_task(nullptr); } catch (EndTask&) {}
    assert(cycles == 0);
}

static void expect(int fl, int fr, int rr, int rl)
{
    assert(currents[0] == fl && currents[1] == fr && currents[2] == rr && currents[3] == rl);
}
