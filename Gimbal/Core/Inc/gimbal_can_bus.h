/**
 * @file gimbal_can_bus.h
 * @brief CAN1 连接 Pitch、Yaw 和底盘，CAN2 单独连接 M2006。
 * @board 云台板
 * @inputs 电机反馈、底盘角速度、电机给定和遥控快照。
 * @outputs 两轴电压帧、M2006 电流帧和底盘遥控帧。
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

typedef struct
{
    uint16_t encoder;
    int16_t rpm;
    uint32_t motor_ms;
    bool motor_received;
    float chassis_rpm;
    uint32_t gyro_ms;
    bool gyro_received;
} YawFeedback;

// CAN1 中断写入的最新一帧：rpm 是 Yaw 电机实际转速，chassis_rpm 是底盘上报的角速度换算值。
extern volatile YawFeedback yaw_feedback;

void gimbal_can_start(void);  // 启动 CAN1、CAN2 和各自的接收中断
void gimbal_can_read_yaw(YawFeedback *feedback);
bool gimbal_can_read_pitch(PitchMotorFeedback *feedback);  // 项目函数，复制最近一帧反馈，首次收帧前返回 false
bool gimbal_can_send_axis_voltages(int16_t pitch_voltage, int16_t yaw_voltage);  // CAN1 同帧提交两轴给定
bool gimbal_can_send_motor2006_current(int16_t current);  // true 表示 7 号 C610 给定已提交到 CAN2 发送邮箱
void gimbal_can_forward_remote(const RC_SBUS_Snapshot *remote, uint32_t now_ms, bool yaw_ready);

extern volatile PitchMotorFeedback pitch_motor_feedback;  // CAN 中断写入，主循环用 gimbal_can_read_pitch 复制整帧
extern volatile int16_t pitch_can_voltage;  // 最近成功提交到 CAN 邮箱的俯仰给定值

#ifdef __cplusplus
}
#endif

#endif
