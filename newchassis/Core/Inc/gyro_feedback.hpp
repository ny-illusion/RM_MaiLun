#pragma once

#include <stdint.h>

#define GYRO_BIAS_SAMPLES   200U  // 上电时保持底盘静止约 1 秒
#define GYRO_MOTION_DPS    50.0f  // 校零期间超过此值，重新累计样本
#define GYRO_TIMEOUT_MS      20U  // 控制任务检查反馈时效的门限

struct gyro_feedback_t
{
    float wz_gyro_radps{};      // 扣除零偏后的底盘 Z 轴角速度，rad/s
    uint32_t last_update_ms{};  // 最后一次成功发布的时间
    uint8_t valid{};            // 已校零并发布过数据，读取后仍需检查时间戳
};

// 仅 IMU 任务调用，SPI 失败时不传入样本。
void gyro_feedback_update(float dps);
void gyro_feedback_get(gyro_feedback_t* out);
