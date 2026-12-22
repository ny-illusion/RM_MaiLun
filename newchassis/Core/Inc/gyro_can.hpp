#pragma once

#include "gyro_feedback.hpp"

#define GYRO_CAN_ID          0x303U
#define GYRO_CAN_MAX_AGE_MS  5U

// 由控制任务调用。仅当新样本已提交到 CAN1 邮箱时返回 true。
bool gyro_can_send(const gyro_feedback_t& gyro);
