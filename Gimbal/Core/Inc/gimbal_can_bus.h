/**
 * @file gimbal_can_bus.h
 * @brief 云台板 CAN1 的电机反馈、电压发送和底盘遥控转发接口。
 * @board 云台板
 * @inputs 5 号 GM6020 编码器帧、俯仰电压给定和遥控快照。
 * @outputs 俯仰电机反馈、0x2FF 电压帧和 0x301 底盘遥控帧。
 */
#ifndef GIMBAL_CAN_BUS_H
#define GIMBAL_CAN_BUS_H

#include "gimbal_remote_input.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    uint16_t encoder;  // GM6020 单圈编码器读数，范围 0～8191
    int16_t rpm;  // 电机反馈的有符号转速，单位 rpm
    int16_t torque_current_raw;  // 电机反馈的有符号转矩电流原始值
    bool received;  // 收到首帧后保持为真，帧计数回绕时也有效
    uint32_t received_ms;  // 最近收到反馈的时间，单位 ms
    uint32_t frame_count;  // 已收到的有效反馈帧数
} PitchMotorFeedback;//pitch反馈

void gimbal_can_start(void);  // 项目函数，开启 CAN1 和俯仰反馈中断
bool gimbal_can_read_pitch(PitchMotorFeedback *feedback);  // 项目函数，复制最近一帧反馈，首次收帧前返回 false
void gimbal_can_send_pitch_voltage(int16_t voltage);  // 项目函数，发送 5 号 GM6020 电压给定
void gimbal_can_forward_remote(const RC_SBUS_Snapshot *remote, uint32_t now_ms);  // 项目函数，每 10 ms 尝试向底盘转发遥控

extern volatile PitchMotorFeedback pitch_motor_feedback;  // CAN 中断写入，主循环用 gimbal_can_read_pitch 复制整帧
extern volatile int16_t pitch_can_voltage;  // 最近成功提交到 CAN 邮箱的俯仰给定值

#ifdef __cplusplus
}
#endif

#endif
