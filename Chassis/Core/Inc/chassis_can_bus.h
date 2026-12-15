/**
 * @file chassis_can_bus.h
 * @brief CAN1、CAN2 启动与底盘角速度上报接口
 * @board 底盘板
 * @vehicle_function 把板间遥控和电机反馈送到各自的接收模块
 * @inputs CAN1 板间和 Yaw 反馈、CAN2 四轮反馈
 * @outputs 遥控快照、轮速、相对角和发往云台的底盘角速度。
 */

#ifndef CHASSIS_CAN_BUS_H
#define CHASSIS_CAN_BUS_H

#include <stdint.h>

void chassis_can_start(void);
void chassis_can_send_gyro(float yaw_rpm, uint32_t sample_ms);

#endif
