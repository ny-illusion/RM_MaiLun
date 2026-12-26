#pragma once

#include "chassis_mix.hpp"
#include "chassis_motor.hpp"
#include <stdint.h>

// 电机 CAN 标准帧 ID
#define MOTOR_CAN_FIRST_ID    0x201U  // 第一个电机反馈 ID
#define MOTOR_CAN_LAST_ID     0x204U  // 最后一个电机反馈 ID
#define MOTOR_CAN_CURRENT_ID  0x200U  // 四个电机共用的电流指令 ID

// 最近一帧电机反馈，由 CAN2 中断写入。motor_feedback[i].real_rpm 是第 i 个电机的实际转速 rpm，
// 顺序：左前、右前、右后、左后，与 chassis_targets.rpm 一一对应。
extern volatile MotorFeedback_t motor_feedback[MOTOR_COUNT];

// CAN2 中断入口。调用方已检查标准数据帧和 DLC。
void motor_can_rx(uint32_t id, const uint8_t data[8]);

// 以下两个接口均由同一个控制任务调用。返回 true 表示已提交到发送邮箱。
bool motor_can_update_1ms(const MotorTargets_t& targets);
uint32_t motor_can_consecutive_tx_failures();
