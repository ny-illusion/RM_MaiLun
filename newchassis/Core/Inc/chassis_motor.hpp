#pragma once

#include "chassis_mix.hpp"
#include <stdint.h>

// 四个底盘电机共用的速度 PI 参数
struct MotorParam_t
{
    float KP{7.0f};                   // 比例系数
    float KI{20.0f};                  // 积分系数，设为 0 时清除积分
    float PidLimit{1500.0f};          // 积分项限幅
    float CurrentLimit{8000.0f};      // 电调电流指令限幅
    uint32_t FeedbackTimeout{20U};    // 电机反馈超时，ms
};

inline volatile MotorParam_t motor_param{};

struct MotorFeedback_t
{
    uint32_t last_ms{};  // 最近一次收到反馈的时间
    int16_t real_rpm{};              // 电机实际转速
    bool valid{};               // 是否收到过有效反馈
};

// 四个电机各自保留积分。
class MotorSpeedLoop
{
public:
    // 根据目标和反馈计算四个电机的电流指令，写入 currents。
    void step(const MotorTargets_t& targets,
              const MotorFeedback_t feedback[MOTOR_COUNT],
              int16_t currents[MOTOR_COUNT],
              uint32_t now_ms,
              float dt_s = 0.001f);

    // 清零四个电机的积分项。
    void reset();

private:
    float integral[MOTOR_COUNT]{};
};

// 控制任务实际使用的速度环对象，四个电机的积分项在 chassis_speed_loop.integral[0..3]。
extern MotorSpeedLoop chassis_speed_loop;

// 速度环观测值：目标转速 - 实际转速，单位 rpm，顺序同 MotorTargets_t::rpm。
inline volatile float dbg_motor_error_rpm[MOTOR_COUNT]{};
