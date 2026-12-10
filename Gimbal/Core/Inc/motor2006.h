/**
 * @file motor2006.h
 * @brief 声明 M2006 转速反馈和速度控制接口。
 * @board 云台板
 * @vehicle_function 为 SA 控制的 M2006 提供转速闭环与停车制动。
 * @inputs C610 的 8 字节反馈帧和本机遥控快照。
 * @outputs 有符号转矩电流给定及板间转发所用的 CAN ID。
 * @dependencies gimbal_remote_input.h、motor2006.c。
 * @note CAN1 接收回调传入 0x205 反馈，主循环每 10 ms 读取一次电流给定。
 */
#ifndef MOTOR2006_H
#define MOTOR2006_H

#include "gimbal_remote_input.h"

#define MOTOR2006_FEEDBACK_ID  0x205U  // C610 设为 5 号
#define MOTOR2006_RELAY_ID     0x302U  // 云台给底盘的电流请求，底盘合入 0x1FF

void Motor2006_ReadFeedback(const uint8_t data[8]);  // 项目函数，在 CAN1 接收中断中更新转子转速和接收时间
int16_t Motor2006_Current(const RC_SBUS_Snapshot *remote);  // 项目函数，结合 SA、SD 和转速反馈计算电流给定

#endif
