/**
 * @file gimbal_yaw_control.c
 * @brief 云台 IMU 稳向、底盘转速前馈和 GM6020 相对转速内环。
 */
#include "gimbal_yaw_control.h"
#include "gimbal_attitude.h"
#include "gimbal_can_bus.h"
#include <math.h>

#define RAD_PER_DEG 0.01745329252f
#define YAW_SC_FOLLOW_MAX 688U  // 与底盘 REMOTE_SC_LOW_THRESHOLD 一致

typedef struct
{
    uint32_t timeout_ms;  // 控制间隔、电机反馈和底盘角速度反馈共用的上限
} YawTimingConfig;

static const YawTimingConfig yaw_timing = {
    .timeout_ms = 20U,
};

typedef struct
{
    float center;
    float half_range;
    float deadband;  // 死区占半量程的比例
    float max_rpm;
} YawStickConfig;

static const YawStickConfig yaw_stick = {
    .center = 1024.0f,
    .half_range = 671.0f,
    .deadband = 0.05f,
    .max_rpm = 35.0f,
};

typedef struct
{
    float kp;       
    float max_rpm;  
} YawHoldConfig;

static const YawHoldConfig yaw_hold = {
    .kp = 12.0f,
    .max_rpm = 15.0f,
};

typedef struct
{
    float kp;            // 对地角速度残差的比例修正，初始值需实车验证
    float trim_max_rpm;  // 修正量的幅值上限
} YawRateConfig;

static const YawRateConfig yaw_rate = {
    .kp = 0.25f,
    .trim_max_rpm = 10.0f,
};

typedef struct
{
    float kp;
    float ki;
    float voltage_limit;  // 电机相对转速环的 CAN 电压给定幅值上限
} YawSpeedPI;

//速度环PID
static const YawSpeedPI yaw_speed_pi = {
    .kp = 160.0f,
    .ki = 160.0f,
    .voltage_limit = 9000.0f,
};

typedef struct
{
    float rate_dps;   // 对地角速度低于此值认为云台没在转
    float motor_rpm;  // 电机相对转速低于此值认为底盘没在转（底盘停转后电机也接近 0）
    uint32_t hold_ms; // 两个条件同时满足并持续这么久，才认为真的停稳
} YawSettleConfig;

static const YawSettleConfig yaw_settle = {
    .rate_dps = 10.0f,
    .motor_rpm = 5.0f,
    .hold_ms = 100U,
};

volatile YawState yaw_state;

volatile uint32_t dbg_yaw_cycle;
volatile float dbg_yaw_stick_rpm;
volatile float dbg_yaw_world_target_rpm;
volatile float dbg_yaw_measured_rpm;
volatile float dbg_yaw_trim_rpm;
volatile float dbg_yaw_rel_target_rpm;
volatile float dbg_yaw_error_rpm;
volatile int16_t dbg_yaw_voltage;

static float stick_fraction(uint16_t raw)
{
    // 与底盘判断摇杆回中的方向、标定和死区一致。
    const float stick = (yaw_stick.center - (float)raw) / yaw_stick.half_range;
    if (fabsf(stick) < yaw_stick.deadband) return 0.0f;
    return fmaxf(-1.0f, fminf(1.0f, stick));
}

static float world_target_rpm(float stick_rpm)
{
    if (stick_rpm != 0.0f)
    {
        yaw_state.holding = false;
        return stick_rpm;
    }

    // SC 三个有效档位共用这个锁定目标，只有松杆或重新使能时才捕获航向。
    if (!yaw_state.holding)
    {
        yaw_state.hold_yaw_deg = gimbal_attitude.yaw_deg;
        yaw_state.holding = true;
    }
    const float error_rad = remainderf(yaw_state.hold_yaw_deg - gimbal_attitude.yaw_deg, 360.0f) * RAD_PER_DEG;
    return fmaxf(-yaw_hold.max_rpm, fminf(yaw_hold.max_rpm, yaw_hold.kp * error_rad));
}

static float relative_target_rpm(float stick_rpm, float chassis_rpm)
{
    dbg_yaw_world_target_rpm = world_target_rpm(stick_rpm);
    dbg_yaw_measured_rpm = gimbal_attitude.yaw_rate_dps / 6.0f;
    dbg_yaw_trim_rpm = yaw_rate.kp * (dbg_yaw_world_target_rpm - dbg_yaw_measured_rpm);
    dbg_yaw_trim_rpm = fmaxf(-yaw_rate.trim_max_rpm, fminf(yaw_rate.trim_max_rpm, dbg_yaw_trim_rpm));
    // 上面几项都在对地坐标系，转换成电机相对速度时才减去底盘转速。
    return dbg_yaw_world_target_rpm + dbg_yaw_trim_rpm - chassis_rpm;
}

// integrate 为假时积分保持原值；clear_integral 为真时积分清零。两者不能同时为真。
static int16_t yaw_voltage(float error_rpm, float dt, bool integrate, bool clear_integral)
{
    const float proportional = yaw_speed_pi.kp * error_rpm;
    if (clear_integral)
    {
        yaw_state.integral_voltage = 0.0f;
    }
    else if (integrate)
    {
        const float candidate = yaw_state.integral_voltage + yaw_speed_pi.ki * error_rpm * dt;
        const float request = proportional + candidate;
        if ((request <= yaw_speed_pi.voltage_limit || error_rpm < 0.0f) &&
            (request >= -yaw_speed_pi.voltage_limit || error_rpm > 0.0f))
            yaw_state.integral_voltage = candidate;
    }
    return (int16_t)fmaxf(-yaw_speed_pi.voltage_limit,
                          fminf(yaw_speed_pi.voltage_limit, proportional + yaw_state.integral_voltage));
}

int16_t gimbal_yaw_control_update(const RC_SBUS_Snapshot *remote, uint32_t elapsed_ms)
{
    YawFeedback feedback;
    gimbal_can_read_yaw(&feedback);
    const uint32_t check_ms = HAL_GetTick();
    const uint16_t sc = remote->channels[REMOTE_SC];
    const bool stabilize = sc >= 300U && sc <= 1748U;
    const bool chassis_valid = feedback.gyro_received && check_ms - feedback.gyro_ms <= yaw_timing.timeout_ms;
    const bool attitude_valid = gimbal_attitude.valid &&
                                check_ms - gimbal_attitude.sample_ms <= GIMBAL_IMU_TIMEOUT_MS;
    yaw_state.ready = elapsed_ms <= yaw_timing.timeout_ms && feedback.motor_received &&
                      check_ms - feedback.motor_ms <= yaw_timing.timeout_ms &&
                      (!stabilize || (chassis_valid && attitude_valid));
    const bool enabled = yaw_state.ready && gimbal_remote_is_enabled(remote, check_ms);

    // 每轮先清零。未使能时速度环不计算，这些值保持 0。
    ++dbg_yaw_cycle;
    dbg_yaw_stick_rpm = 0.0f;
    dbg_yaw_world_target_rpm = 0.0f;
    dbg_yaw_measured_rpm = 0.0f;
    dbg_yaw_trim_rpm = 0.0f;
    dbg_yaw_rel_target_rpm = 0.0f;
    dbg_yaw_error_rpm = 0.0f;
    dbg_yaw_voltage = 0;
    if (enabled)
    {
        const float dt = elapsed_ms * 0.001f;
        dbg_yaw_stick_rpm = stick_fraction(remote->channels[REMOTE_YAW]) * yaw_stick.max_rpm;
        // SC0 三个运动通道回中时不累积速度误差，仍保持航向并补偿底盘转速。
        const bool follow_stop = stabilize && sc <= YAW_SC_FOLLOW_MAX && dbg_yaw_stick_rpm == 0.0f &&
                                 stick_fraction(remote->channels[REMOTE_FORWARD]) == 0.0f &&
                                 stick_fraction(remote->channels[REMOTE_STRAFE]) == 0.0f;
        if (!stabilize) yaw_state.holding = false;
        dbg_yaw_rel_target_rpm =
            stabilize ? relative_target_rpm(dbg_yaw_stick_rpm, feedback.chassis_rpm) : dbg_yaw_stick_rpm;
        dbg_yaw_error_rpm = dbg_yaw_rel_target_rpm - feedback.rpm;

        // 摇杆回中后不再累积速度误差。但底盘刚停止自旋时还在减速，这时若把积分清掉，
        // 电压会突然跳变，云台被带偏。所以先判断是否真的停稳：对地角速度和电机转速
        // 都低于阈值并持续 hold_ms。停稳前积分保持不变，停稳后才清零。
        const float world_rate_dps = attitude_valid ? gimbal_attitude.yaw_rate_dps : 0.0f;
        const bool stopped = fabsf(world_rate_dps) <= yaw_settle.rate_dps &&
                             fabsf((float)feedback.rpm) <= yaw_settle.motor_rpm;
        if (!stopped) yaw_state.stopped_since_ms = check_ms;
        yaw_state.integral_hold = (check_ms - yaw_state.stopped_since_ms) < yaw_settle.hold_ms;

        const bool centered = follow_stop || (!stabilize && dbg_yaw_stick_rpm == 0.0f);
        const bool clear_integral = centered && !yaw_state.integral_hold;
        dbg_yaw_voltage = yaw_voltage(dbg_yaw_error_rpm, dt, !centered, clear_integral);
    }
    else
    {
        yaw_state.holding = false;
        yaw_state.integral_voltage = 0.0f;
        yaw_state.integral_hold = false;
    }
    return dbg_yaw_voltage;
}

bool gimbal_yaw_control_is_ready(void)
{
    return yaw_state.ready;
}

void gimbal_yaw_control_reset_integral(void)
{
    yaw_state.integral_voltage = 0.0f;
}
