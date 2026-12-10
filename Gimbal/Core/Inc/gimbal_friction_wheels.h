/**
 * @file gimbal_friction_wheels.h
 * @brief 定义两路摩擦轮电调的脉宽参数并声明控制入口。
 * @board 云台板
 * @vehicle_function 提供左右摩擦轮的上电启动和主循环更新接口。
 * @inputs 调用启动函数前完成 TIM1 初始化，主循环反复调用更新函数。
 * @outputs 双轮 PWM 的停车脉宽和运行脉宽参数。
 * @dependencies gimbal_friction_wheels.c、CubeMX 生成的 TIM1 配置。
 * @note 三个输出脉宽均设为 0 时，两路信号持续为低电平。
 */
#ifndef GIMBAL_FRICTION_WHEELS_H
#define GIMBAL_FRICTION_WHEELS_H

#include <stdbool.h>

#define FRICTION_ESC_MIN_US    1040U  // 电调接收的最小脉宽，单位 µs
#define FRICTION_ESC_MAX_US    1960U  // 电调接收的最大脉宽，单位 µs
#define FRICTION_STOP_US       1040U  // 两轮共用的停车脉宽，单位 µs
#define FRICTION_LEFT_RUN_US   1700U  // 左轮试转脉宽，单位 µs
#define FRICTION_RIGHT_RUN_US  1700U  // 右轮试转脉宽，单位 µs

void gimbal_friction_wheels_start(void);  // 项目函数，开启双路 PWM 并输出停车脉宽
void gimbal_friction_wheels_update(bool enabled);  // 项目函数，按有效的 SD 开关状态更新双轮脉宽

#endif
