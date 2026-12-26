#include "chassis_motor.hpp"
#include <algorithm>
#include <cmath>

void MotorSpeedLoop::reset()
{
    for (int i = 0; i < MOTOR_COUNT; ++i)
    {
        integral[i] = 0.0f;
    }
}

void MotorSpeedLoop::step(const MotorTargets_t& targets,
                          const MotorFeedback_t feedback[MOTOR_COUNT],
                          int16_t currents[MOTOR_COUNT],
                          uint32_t now_ms,
                          float dt_s)
{
    // 即使复用上次的输出数组，失能或反馈超时也必须输出零电流。
    for (int i = 0; i < MOTOR_COUNT; ++i)
    {
        currents[i] = 0;
    }

    // 每轮只读一次调参值，确保四个电机使用同一组系数。
    const float kp = motor_param.KP;
    const float ki = motor_param.KI;
    const float pid_limit = motor_param.PidLimit;
    const float current_limit = motor_param.CurrentLimit;
    const uint32_t timeout_ms = motor_param.FeedbackTimeout;

    if (!targets.enabled || !std::isfinite(dt_s) || dt_s <= 0.0f ||
        !std::isfinite(kp) || kp < 0.0f || !std::isfinite(ki) || ki < 0.0f ||
        !std::isfinite(pid_limit) || pid_limit < 0.0f ||
        !std::isfinite(current_limit) || current_limit <= 0.0f ||
        current_limit > INT16_MAX || timeout_ms == 0U)
    {
        reset();
        return;
    }

    bool stopping = true;
    for (int i = 0; i < MOTOR_COUNT; ++i)
    {
        const MotorFeedback_t& sample = feedback[i];
        if (!sample.valid || now_ms - sample.last_ms > timeout_ms ||
            !std::isfinite(targets.rpm[i]))
        {
            reset();
            return;
        }
        if (targets.rpm[i] != 0.0f)
        {
            stopping = false;
        }
    }

    // 整车停车只保留比例制动。斜行时单轮目标为零仍执行 PI。
    if (stopping || ki == 0.0f)
    {
        reset();
    }

    for (int i = 0; i < MOTOR_COUNT; ++i)
    {
        dbg_motor_error_rpm[i] = targets.rpm[i] - feedback[i].real_rpm;
        const float error = dbg_motor_error_rpm[i];
        const float p = kp * error;
        // 在线调低积分限幅时，即使正在限流也要限制已有的积分。
        integral[i] = std::clamp(integral[i], -pid_limit, pid_limit);
        const float output = p + integral[i];

        // 饱和时只允许能使输出退出饱和的积分方向。
        const bool windup = (output >= current_limit && error > 0.0f) ||
                            (output <= -current_limit && error < 0.0f);
        if (!stopping && !windup)
        {
            integral[i] = std::clamp(integral[i] + ki * error * dt_s,
                                     -pid_limit, pid_limit);
        }
        currents[i] = static_cast<int16_t>(
            std::clamp(p + integral[i], -current_limit, current_limit));
    }
}
