/**
 * @file gimbal_pitch_control.h
 * @brief 定义云台对地调平参数，并声明主循环控制入口。
 * @board 云台板
 * @vehicle_function 以 IMU 的对地俯仰角控制 5 号 GM6020。
 * @inputs CH2 摇杆、实测上下机械限位、电机方向和 IMU 水平参考值。
 * @outputs 俯仰控制参数和 CH2 目标角的调试变量。
 * @dependencies gimbal_pitch_control.c、gimbal_attitude.c、gimbal_can_bus.c。
 * @note 编码器两端读数用于机械限位，实际水平参考值由 IMU 标定。
 */
#ifndef GIMBAL_PITCH_CONTROL_H
#define GIMBAL_PITCH_CONTROL_H

#include "gimbal_remote_input.h"

#define PITCH_VOLTAGE_LIMIT     7000.0f  // GM6020 的 CAN 电压给定幅值上限
#define PITCH_INTEGRAL_LIMIT    1500.0f  // PID 积分项的驱动给定上限

typedef struct
{
    float kp;  // 根据对地俯仰角误差计算比例项
    float ki;  // 积分补偿持续的角度偏差
    float kd;  // 根据 IMU 俯仰角速度提供微分阻尼
} PitchPidGains;

#define PITCH_ENCODER_MIN        4235U  // 实测前仰下限，编码器读数较小的一端
#define PITCH_ENCODER_MAX        5735U  // 实测后仰上限，编码器读数较大的一端
#define PITCH_MOTOR_SIGN         1      // 后仰时编码器和换轴后的 Pitch 均增大
#define PITCH_IMU_LEVEL_DEG      0.0f   // 云台实际摆平时的 gimbal_attitude.pitch_deg
#define PITCH_GRAVITY_LEVEL_VOLTAGE (-4000.0f)  // 水平时抵消后倒重力矩的 CAN 电压给定
#define PITCH_STICK_RANGE_DEG    20.0f  // CH2 满杆时的对地俯仰角偏移，单位 °
#define PITCH_STICK_DIRECTION    1.0f   // 原始值增大时后仰，摇杆方向相反时改为 −1

extern volatile float pitch_target_deg;  // CH2 给出的目标俯仰角，单位 °
extern volatile bool pitch_control_enabled;  // 本轮通过遥控和反馈检查，允许输出
extern volatile uint16_t pitch_control_encoder;  // 与本轮控制给定对应的编码器快照
extern volatile int16_t pitch_control_rpm;  // 同一帧 0x209 的转速和转矩电流
extern volatile int16_t pitch_control_current_raw;

int16_t gimbal_pitch_control_update(const RC_SBUS_Snapshot *remote, uint32_t elapsed_ms);  // 返回本轮俯仰电压给定

#endif
