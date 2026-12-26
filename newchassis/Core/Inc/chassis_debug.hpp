#pragma once

// ===== 运行时调试观测变量（调试器 Live Watch 直接添加这些名字） =====
// 这些不是副本：原来函数里的局部变量现在直接定义成全局变量，函数既往里写、也从这里读。
// 控制代码不再读取的观测值全部加了 volatile，否则编译器会把"只写不读"的赋值优化掉，
// 调试器里就看不到变化。
// 命名规则：
//   dbg_      开头：只用于观测的数值
//   chassis_  开头：控制任务正在使用的状态，代码本身会读写，所以不会被优化掉
// 用法：dbg_ctrl_cycle 每个控制周期（1 ms）加 1。它不增长说明底盘任务没有运行，
//       其余变量都是旧值，不要据此判断。

#include <cstdint>
#include "chassis_mix.hpp"
#include "chassis_motor.hpp"
#include "robot_input.hpp"

// ---- 底盘控制任务当前的状态 ----
inline robot_input_t chassis_input;        // 遥控映射结果。move_x 前后、move_y 左右、move_z 旋转，范围 -1～1
inline chassis_command_t chassis_command;  // chassis_ctrl_step 的输出（已换到车体坐标系），单位 m/s、rad/s
inline MotorTargets_t chassis_targets;     // 四个电机的目标转速 rpm，顺序：左前、右前、右后、左后
inline int16_t chassis_motor_current[MOTOR_COUNT]{};  // 实际提交给四个电调的电流指令

// ---- chassis_ctrl_step 内部观测值 ----
inline volatile std::uint32_t dbg_ctrl_cycle{};   // 控制周期计数，1 kHz
inline volatile float dbg_vx_world{};       // 摇杆映射出的前后速度，m/s，方向以云台为准
inline volatile float dbg_vy_world{};       // 摇杆映射出的左右速度，m/s，方向以云台为准
inline volatile float dbg_yaw_rel{};        // 云台相对底盘的偏航角，rad，0 表示对正
inline volatile float dbg_turn_error{};     // 跟随云台的偏差，rad
inline volatile float dbg_follow_damp{};    // 跟随的阻尼项（Kd × 相对角速度），rad/s
