/**
 * @file gimbal_yaw_control.c
 * @brief 云台板用本地编码器和底盘角速度控制 6 号 GM6020。
 */
#include "gimbal_yaw_control.h"
#include "gimbal_can_bus.h"
#include <math.h>

#define YAW_PERIOD_MS 2U
#define YAW_TIMEOUT_MS 20U
#define YAW_MAX_RPM 50.0f
#define YAW_HOLD_KP 12.0f
#define YAW_HOLD_MAX_RPM 15.0f
#define YAW_SPEED_KP 160.0f
#define YAW_SPEED_KI 160.0f
#define YAW_VOLTAGE_LIMIT 9000.0f
#define TWO_PI 6.283185307f

static float integral_voltage;
static bool holding;
static float hold_encoder_rad;

static float yaw_stick_rpm(uint16_t raw)
{
    // 与底盘判断摇杆回中的方向、标定和死区一致。
    const float stick = (1024.0f - (float)raw) / 671.0f;
    if (fabsf(stick) < 0.05f) return 0.0f;
    return fmaxf(-1.0f, fminf(1.0f, stick)) * YAW_MAX_RPM;
}

static float relative_target_rpm(float stick_rpm, const YawFeedback *feedback, float dt)
{
    if (stick_rpm != 0.0f)
    {
        holding = false;
        return stick_rpm - feedback->chassis_rpm;
    }

    // 回中时锁定当前航向。底盘转过的角度从相对目标中扣除，编码器零点在求差时抵消。
    const float encoder_rad = (float)feedback->encoder * (TWO_PI / 8192.0f);
    if (!holding)
    {
        hold_encoder_rad = encoder_rad;
        holding = true;
    }
    else
    {
        const float chassis_step = feedback->chassis_rpm * (TWO_PI / 60.0f) * dt;
        hold_encoder_rad = remainderf(hold_encoder_rad - chassis_step, TWO_PI);
    }
    const float error_rad = remainderf(hold_encoder_rad - encoder_rad, TWO_PI);
    const float correction = fmaxf(-YAW_HOLD_MAX_RPM, fminf(YAW_HOLD_MAX_RPM, YAW_HOLD_KP * error_rad));
    return correction - feedback->chassis_rpm;
}

static int16_t yaw_voltage(float error_rpm, float dt, bool brake)
{
    const float proportional = YAW_SPEED_KP * error_rpm;
    if (brake)
    {
        integral_voltage = 0.0f;
    }
    else
    {
        const float candidate = integral_voltage + YAW_SPEED_KI * error_rpm * dt;
        const float request = proportional + candidate;
        if ((request <= YAW_VOLTAGE_LIMIT || error_rpm < 0.0f) &&
            (request >= -YAW_VOLTAGE_LIMIT || error_rpm > 0.0f))
            integral_voltage = candidate;
    }
    return (int16_t)fmaxf(-YAW_VOLTAGE_LIMIT, fminf(YAW_VOLTAGE_LIMIT, proportional + integral_voltage));
}

void gimbal_yaw_control_update(const RC_SBUS_Snapshot *remote, uint32_t now_ms)
{
    static uint32_t last_ms;
    const uint32_t elapsed_ms = now_ms - last_ms;
    if (elapsed_ms < YAW_PERIOD_MS) return;
    last_ms = now_ms;

    YawFeedback feedback;
    gimbal_can_read_yaw(&feedback);
    const uint32_t check_ms = HAL_GetTick();
    const uint16_t sc = remote->channels[REMOTE_SC];
    const bool stabilize = sc >= 300U && sc <= 1748U;
    const bool gyro_valid = feedback.gyro_received && check_ms - feedback.gyro_ms <= YAW_TIMEOUT_MS;
    const bool enabled = gimbal_remote_is_enabled(remote, check_ms) &&
                         elapsed_ms <= YAW_TIMEOUT_MS && feedback.motor_received &&
                         check_ms - feedback.motor_ms <= YAW_TIMEOUT_MS && (!stabilize || gyro_valid);
    int16_t voltage = 0;
    if (enabled)
    {
        const float dt = elapsed_ms * 0.001f;
        const float stick = yaw_stick_rpm(remote->channels[REMOTE_YAW]);
        if (!stabilize) holding = false;
        const float target = stabilize ? relative_target_rpm(stick, &feedback, dt) : stick;
        voltage = yaw_voltage(target - feedback.rpm, dt, !stabilize && stick == 0.0f);
    }
    else
    {
        holding = false;
        integral_voltage = 0.0f;
    }
    if (!gimbal_can_send_yaw_voltage(voltage)) integral_voltage = 0.0f;
}
