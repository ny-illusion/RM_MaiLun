/**
 * @file gimbal_attitude.h
 * @brief 声明云台 BMI088 姿态采样接口。
 * @board 云台板
 * @vehicle_function 提供对地俯仰角和俯仰角速度。
 * @inputs SPI1、BMI088 加速度和角速度、本机采样间隔。
 * @outputs 姿态有效标志和供调试器观察的俯仰数据。
 * @dependencies gimbal_attitude.c、CubeMX 生成的 SPI1 和片选 GPIO。
 * @note 完成陀螺仪零偏校准并取得有效姿态后，才可使用俯仰角反馈。
 */
#ifndef GIMBAL_ATTITUDE_H
#define GIMBAL_ATTITUDE_H

#include <stdbool.h>
#include <stdint.h>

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
    bool valid;            // 本次解算完成后置位，供俯仰闭环判断
} GimbalAttitude;

extern volatile ImuStatus imu_status;           // 上电时更新的芯片诊断信息
extern volatile GimbalAttitude gimbal_attitude;  // 俯仰控制使用的最近一次姿态

void gimbal_attitude_start(void);  // 项目函数，在 SPI1 初始化之后配置 BMI088
bool gimbal_attitude_update(uint32_t elapsed_ms);  // 项目函数，采样并更新姿态，返回本次姿态是否可用

#endif
