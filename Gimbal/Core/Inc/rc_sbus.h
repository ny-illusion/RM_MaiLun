/**
 * @file rc_sbus.h
 * @brief 保留原有 SBUS 头文件包含路径。
 * @board 云台板
 * @vehicle_function 让已有调用方继续读取云台板的遥控输入。
 * @inputs 已有代码中的 rc_sbus.h 包含指令。
 * @outputs 原有通道宏、遥控快照类型和接收函数声明。
 * @dependencies gimbal_remote_input.h。
 * @note 重构说明：本文件行为与原代码保持一致。实际声明集中在接收模块的头文件中。
 */
#ifndef RC_SBUS_H
#define RC_SBUS_H

#include "gimbal_remote_input.h"

#endif
