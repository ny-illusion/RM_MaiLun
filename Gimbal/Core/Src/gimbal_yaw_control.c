/**
 * @file gimbal_yaw_control.c
 * @brief 云台 IMU 稳向、底盘转速前馈和 GM6020 相对转速内环。
 */
#include "gimbal_yaw_control.h"
#include "gimbal_attitude.h"
#include "gimbal_can_bus.h"
#include <math.h>

#define YAW_PERIOD_MS 2U
#define YAW_TIMEOUT_MS 20U
#define YAW_MAX_RPM 50.0f
#define YAW_HOLD_KP 12.0f  // rpm/rad
#define YAW_HOLD_MAX_RPM 15.0f
#define YAW_RATE_KP 0.25f  // 对地角速度残差的比例修正，初始值需实车验证
#define YAW_RATE_TRIM_MAX_RPM 10.0f
#define YAW_SPEED_KP 160.0f
#define YAW_SPEED_KI 160.0f
#define YAW_VOLTAGE_LIMIT 9000.0f
#define RAD_PER_DEG 0.01745329252f

static float integral_voltage;
static bool holding;
static float hold_yaw_deg;

static float yaw_stick_rpm(uint16_t raw)
{
    // 与底盘判断摇杆回中的方向、标定和死区一致。
    const float stick = (1024.0f - (float)raw) / 671.0f;
    if (fabsf(stick) < 0.05f) return 0.0f;
    return fmaxf(-1.0f, fminf(1.0f, stick)) * YAW_MAX_RPM;
}

static float world_target_rpm(float stick_rpm)
{
    if (stick_rpm != 0.0f)
    {
        holding = false;
        return stick_rpm;
    }

    // SC 三个有效档位共用这个锁定目标，只有松杆或重新使能时才捕获航向。
    if (!holding)
    {
        hold_yaw_deg = gimbal_attitude.yaw_deg;
        holding = true;
    }
    const float error_rad = remainderf(hold_yaw_deg - gimbal_attitude.yaw_deg, 360.0f) * RAD_PER_DEG;
    return fmaxf(-YAW_HOLD_MAX_RPM, fminf(YAW_HOLD_MAX_RPM, YAW_HOLD_KP * error_rad));
}

static float relative_target_rpm(float stick_rpm, float chassis_rpm)
{
    const float target = world_target_rpm(stick_rpm);
    const float measured = gimbal_attitude.yaw_rate_dps / 6.0f;
    const float trim = YAW_RATE_KP * (target - measured);
    const float limited_trim = fmaxf(-YAW_RATE_TRIM_MAX_RPM, fminf(YAW_RATE_TRIM_MAX_RPM, trim));
    // 上面两项都在对地坐标系，转换成电机相对速度时才减去底盘转速。
    return target + limited_trim - chassis_rpm;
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

bool gimbal_yaw_control_update(const RC_SBUS_Snapshot *remote, uint32_t now_ms)
{
    static uint32_t last_ms;
    static bool ready;
    const uint32_t elapsed_ms = now_ms - last_ms;
    if (elapsed_ms < YAW_PERIOD_MS) return ready;
    last_ms = now_ms;

    YawFeedback feedback;
    gimbal_can_read_yaw(&feedback);
    const uint32_t check_ms = HAL_GetTick();
    const uint16_t sc = remote->channels[REMOTE_SC];
    const bool stabilize = sc >= 300U && sc <= 1748U;
    const bool chassis_valid = feedback.gyro_received && check_ms - feedback.gyro_ms <= YAW_TIMEOUT_MS;
    const bool attitude_valid = gimbal_attitude.valid &&
                                check_ms - gimbal_attitude.sample_ms <= GIMBAL_IMU_TIMEOUT_MS;
    ready = elapsed_ms <= YAW_TIMEOUT_MS && feedback.motor_received &&
            check_ms - feedback.motor_ms <= YAW_TIMEOUT_MS &&
            (!stabilize || (chassis_valid && attitude_valid));
    const bool enabled = ready && gimbal_remote_is_enabled(remote, check_ms);
    int16_t voltage = 0;
    if (enabled)
    {
        const float dt = elapsed_ms * 0.001f;
        const float stick = yaw_stick_rpm(remote->channels[REMOTE_YAW]);
        if (!stabilize) holding = false;
        const float target = stabilize ? relative_target_rpm(stick, feedback.chassis_rpm) : stick;
        voltage = yaw_voltage(target - feedback.rpm, dt, !stabilize && stick == 0.0f);
    }
    else
    {
        holding = false;
        integral_voltage = 0.0f;
    }
    if (!gimbal_can_send_yaw_voltage(voltage)) integral_voltage = 0.0f;
    return ready;
}
