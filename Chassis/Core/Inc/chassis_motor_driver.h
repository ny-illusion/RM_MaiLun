/**
 * @file chassis_motor_driver.h
 * @brief 声明底盘电机驱动接口和轮电机 CAN 标识。
 * @board 底盘板
 * @vehicle_function 根据四轮转速反馈和目标转速计算各轮电流。
 * @inputs CAN1 四轮反馈、期望转速、使能和控制周期。
 * @outputs 四轮电流帧。
 * @dependencies main.h 中的 CAN 类型与 chassis_motion_types.h。
 * @note CAN 接收回调写入轮速，TIM6 控制循环读取快照。
 */
#ifndef CHASSIS_MOTOR_DRIVER_H
#define CHASSIS_MOTOR_DRIVER_H

#include "main.h"
#include "chassis_motion_types.h"

#define CHASSIS_MOTOR_CAN_TX_ID 0x200U
#define CHASSIS_MOTOR_CAN_RX_FIRST_ID 0x201U
#define CHASSIS_MOTOR_CAN_RX_LAST_ID 0x204U
void ChassisMotor_Init(void);  // 项目函数，复位四轮反馈、积分和电流指令
void ChassisMotor_ReadCAN(const CAN_RxHeaderTypeDef *header, const uint8_t *data);  // 项目函数，读取 0x201～0x204 四轮转速

void ChassisMotor_Update(const float target_rpm[CHASSIS_WHEEL_COUNT],  // 项目函数，用速度 PI 计算四轮电流并发送 0x200
                         uint8_t enabled, float dt_s);  // 项目函数，用速度 PI 计算四轮电流并发送 0x200
#endif
