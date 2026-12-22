/**
 * @file gimbal_attitude.h
 * @brief 声明云台 BMI088 姿态采样接口。
 * @board 云台板
 * @vehicle_function 为 Pitch 和 Yaw 共用一次姿态采样。
 * @inputs SPI1、BMI088 加速度和角速度、本机采样间隔。
 * @outputs 俯仰角、相对航向、两轴角速度和采样时间。
 * @dependencies gimbal_attitude.c、CubeMX 生成的 SPI1 和片选 GPIO。
 * @note 航向从首次有效姿态起算，六轴 IMU 无绝对航向参考。
 */
#ifndef GIMBAL_ATTITUDE_H
#define GIMBAL_ATTITUDE_H

#include <stdbool.h>
#include <stdint.h>

#define GIMBAL_IMU_PERIOD_MS 5U
#define GIMBAL_IMU_TIMEOUT_MS 20U

typedef struct
{
    uint8_t accel_id;  // BMI088 加速度计芯片 ID，正常为 0x1E
    uint8_t gyro_id;   // BMI088 陀螺仪芯片 ID，正常为 0x0F
    bool configured;   // 两个芯片 ID 和配置寄存器均已核对
} ImuStatus;

typedef struct
{
    float pitch_deg;       // 对地俯仰角，后仰为正，单位 °
    float pitch_rate_dps;  // 对地俯仰角速度，单位 °/s
    float yaw_deg;         // 对地相对航向，单位 °，按整圈回绕
    float yaw_rate_dps;    // 对地航向变化率，逆时针为正，单位 °/s
    uint32_t sample_ms;    // 本轮采样开始时间
    bool valid;            // 两轴共用的本轮姿态有效标志
    bool accel_rejected;   // 自旋中加速度方向与陀螺仪预测不符，本轮未用于校正
} GimbalAttitude;

extern volatile ImuStatus imu_status;           // 上电时更新的芯片诊断信息
extern volatile GimbalAttitude gimbal_attitude;

void gimbal_attitude_start(void);  // 项目函数，在 SPI1 初始化之后配置 BMI088
bool gimbal_attitude_update(uint32_t sample_ms, uint32_t elapsed_ms, bool chassis_spinning);

#endif
