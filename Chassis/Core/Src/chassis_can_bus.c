/**
 * @file chassis_can_bus.c
 * @brief CAN1 收发与底盘角速度上报
 * @board 底盘板
 * @vehicle_function 把板间遥控和电机反馈送到各自的接收模块
 * @inputs CAN1 FIFO0 帧头及载荷
 * @outputs 遥控快照、轮速、相对角和发往云台的底盘角速度。
 * @dependencies can.h、chassis_remote_communication.h、chassis_motor_driver.h、chassis_control_loop.h
 */

#include "chassis_can_bus.h"
#include "can.h"
#include "chassis_motor_driver.h"
#include "chassis_control_loop.h"
#include "chassis_remote_communication.h"
#include <math.h>

// 共用 CAN1 时底盘只采集相对角，供四轮坐标变换和跟随使用。
#define CHASSIS_HEADING_FEEDBACK_ID 0x20AU
#define HEADING_ENCODER_COUNTS 8192U
#define HEADING_ZERO_RAW 3000  // 云台正对麦轮底盘车头时的 Yaw 编码器实测值
#define CHASSIS_GYRO_ID 0x303U

void chassis_can_start(void)
{
    CAN_FilterTypeDef filter = {0};
    filter.SlaveStartFilterBank = 14;  // CAN1 使用滤波器组 0～13
    filter.FilterBank = 0;
    filter.FilterMode = CAN_FILTERMODE_IDMASK;
    filter.FilterScale = CAN_FILTERSCALE_32BIT;
    filter.FilterIdHigh = 0x0000;
    filter.FilterIdLow = 0x0000;
    filter.FilterMaskIdHigh = 0x0000;  // 接收所有编号，回调再按 ID 分派
    filter.FilterMaskIdLow = 0x0000;
    filter.FilterFIFOAssignment = CAN_RX_FIFO0;
    filter.FilterActivation = ENABLE;
    HAL_CAN_ConfigFilter(&hcan1, &filter);  // HAL 库，写入 CAN 硬件滤波规则
    HAL_CAN_Start(&hcan1);  // HAL 库，启动 CAN 控制器
}

// TIM6 在四轮帧之后发布新采样。只发送实测角速度，避免重复发送旧值刷新对端时间戳。
void chassis_can_send_gyro(float yaw_rpm, uint32_t sample_ms)
{
    static uint32_t last_sample_ms;
    static uint32_t mailbox;
    const uint32_t age_ms = HAL_GetTick() - sample_ms;
    if (sample_ms == last_sample_ms && age_ms < 5U) return;
    if (mailbox && HAL_CAN_IsTxMessagePending(&hcan1, mailbox) &&
        (hcan1.Instance->sTxMailBox[POSITION_VAL(mailbox)].TIR >> 21) == CHASSIS_GYRO_ID)
    {
        HAL_CAN_AbortTxRequest(&hcan1, mailbox);
        return;
    }

    // 采样周期为 5 ms，超过一个周期的旧数据不再提交。
    if (age_ms >= 5U || !isfinite(yaw_rpm)) return;
    // 标准数据帧，2 字节大端有符号数，单位 0.02 rpm。
    const float scaled = fmaxf(-32768.0f, fminf(32767.0f, yaw_rpm * 50.0f));
    const uint16_t bits = (uint16_t)(int16_t)roundf(scaled);
    uint8_t data[8] = {(uint8_t)(bits >> 8), (uint8_t)bits};
    CAN_TxHeaderTypeDef header = {
        .StdId = CHASSIS_GYRO_ID, .IDE = CAN_ID_STD, .RTR = CAN_RTR_DATA, .DLC = 2U,
    };
    if (HAL_CAN_AddTxMessage(&hcan1, &header, data, &mailbox) == HAL_OK)
        last_sample_ms = sample_ms;
}

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)  // HAL 回调，项目实现；取出 CAN1 消息并分派遥控和电机帧
{
    CAN_RxHeaderTypeDef header;
    uint8_t data[8];
    if (hcan->Instance != CAN1) return;

    while (HAL_CAN_GetRxFifoFillLevel(hcan, CAN_RX_FIFO0) > 0)  // HAL 库，读取 FIFO0 中待处理的帧数
    {
        if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &header, data) != HAL_OK) break;  // HAL 库，从 FIFO0 取出帧头和数据
        if (header.IDE != CAN_ID_STD || header.RTR != CAN_RTR_DATA || header.DLC != 8U)
            continue;
        if (header.StdId == CHASSIS_REMOTE_CAN_ID)  // 0x301 是云台板每 10 ms 发送的遥控帧
        {
            ChassisRemote_ReceiveCAN(data);  // 项目函数，解包云台 0x301，并记录底盘本机接收时间
        }
        else if (header.StdId == CHASSIS_HEADING_FEEDBACK_ID)
        {
            const uint16_t raw = ((uint16_t)data[0] << 8) | data[1];
            if (raw >= HEADING_ENCODER_COUNTS) continue;
            const int32_t delta = (int32_t)raw - HEADING_ZERO_RAW;
            ChassisApp_SetGimbalFeedback((float)delta * (6.283185307f / HEADING_ENCODER_COUNTS));
        }
        else if (header.StdId >= CHASSIS_MOTOR_CAN_RX_FIRST_ID &&
                 header.StdId <= CHASSIS_MOTOR_CAN_RX_LAST_ID)
        {
            ChassisMotor_ReadCAN(&header, data);
        }
    }
}
