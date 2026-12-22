/**
 * @file motor2006.h
 * @brief 声明 M2006 转速反馈和速度控制接口。
 * @board 云台板
 * @vehicle_function 按住 SH 时执行转速闭环，松开后用反向电流制动，接近静止时撤去电流。
 * @inputs C610 的 8 字节反馈帧和本机遥控快照。
 * @outputs 有符号转矩电流给定。
 * @dependencies gimbal_remote_input.h、motor2006.c。
 * @note 云台板 CAN2 接收反馈并直接发送电流给定。
 */
#ifndef MOTOR2006_H
#define MOTOR2006_H

#include "gimbal_remote_input.h"

#define MOTOR2006_FEEDBACK_ID  0x207U  // C610 设为 7 号
#define MOTOR2006_COMMAND_ID   0x1FFU

void Motor2006_ReadFeedback(const uint8_t data[8]);  // 项目函数，在 CAN2 接收中断中更新转子转速和接收时间
int16_t Motor2006_Current(const RC_SBUS_Snapshot *remote);  // 项目函数，结合 SH、SD 和转速反馈计算电流给定
void Motor2006_Update(const RC_SBUS_Snapshot *remote, uint32_t now_ms);

#endif
