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
    .max_rpm = 50.0f,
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

// SC1/SC2 自旋过渡参数。这里的 rpm 指对地角速度，不是底盘电机转速。
typedef struct
{
    float start_lead_rpm;
    uint32_t start_window_ms;
    uint32_t release_ms;
    float lock_rate_rpm;
    uint32_t settle_ms;
} YawSpinConfig;

static const YawSpinConfig yaw_spin = {
    .start_lead_rpm = 0.2f,  // 左旋起步的预补偿上限，设为 0 可单独关闭
    .start_window_ms = 25U,  // 最长补偿时间，底盘实测转速上升时提前退出
    .release_ms = 50U,       // 松杆后对地目标转速降到零的时间
    .lock_rate_rpm = 0.5f,   // 实测转速降至此值时锁定当前航向
    .settle_ms = 50U,        // 目标归零后最多再等多久，防止噪声导致一直不锁定
};

typedef struct
{
    float kp;
    float ki;
    float voltage_limit;  // 电机相对转速环的 CAN 电压给定幅值上限
} YawSpeedPI;

//速度环PID
static const YawSpeedPI yaw_speed_pi = {
    .kp = 500.0f,
    .ki = 50.0f,
    .voltage_limit = 9000.0f,
};

typedef struct
{
    float from_rpm;    // 松杆前的指令，开始减速时用实测转速限制
    float target_rpm;  // 本轮对地减速目标
    uint32_t elapsed_ms;
} YawRelease;

typedef struct
{
    float integral_voltage;  // 跨周期保留的速度环积分给定
    float hold_yaw_deg;      // 锁定时捕获的航向，仅在 holding 为真时使用
    bool holding;
    bool ready;              // 最近一个速度环周期的反馈就绪状态
    bool spin_filter_valid;
    float spin_rate_diff_rpm;  // 电机加底盘的合成对地转速与云台 IMU 读数之差
    uint8_t queued_spin;       // 最近成功提交给 CAN1 的自旋档位
    uint32_t start_ms;
    float start_chassis_rpm;
    float start_lead_rpm;      // 尚未被底盘实测转速覆盖的预补偿
    YawRelease release;
} YawState;

static YawState yaw_state;

static float stick_fraction(uint16_t raw)
{
    // 与底盘判断摇杆回中的方向、标定和死区一致。
    const float stick = (yaw_stick.center - (float)raw) / yaw_stick.half_range;
    if (fabsf(stick) < yaw_stick.deadband) return 0.0f;
    return fmaxf(-1.0f, fminf(1.0f, stick));
}

static uint8_t spin_level(const RC_SBUS_Snapshot *remote)
{
    const uint16_t sc = remote->channels[REMOTE_SC];
    if (sc <= YAW_SC_FOLLOW_MAX || sc > 1748U) return 0U;
    return gimbal_remote_high_spin(remote) ? 2U : 1U;
}

void gimbal_yaw_control_remote_queued(const RC_SBUS_Snapshot *remote, uint32_t now_ms)
{
    // 从第一次提交新档位开始计时，避免重复帧、邮箱忙或遥控失联时提前补偿。
    const uint8_t level = yaw_state.ready && gimbal_remote_is_enabled(remote, now_ms)
                              ? spin_level(remote) : 0U;
    if (level == yaw_state.queued_spin) return;
    if (level > yaw_state.queued_spin)
    {
        YawFeedback feedback;
        gimbal_can_read_yaw(&feedback);
        yaw_state.start_ms = now_ms;
        yaw_state.start_chassis_rpm = feedback.chassis_rpm;
        yaw_state.start_lead_rpm = yaw_spin.start_lead_rpm;
    }
    else
        yaw_state.start_lead_rpm = 0.0f;
    yaw_state.queued_spin = level;
}

static float spin_start_lead(uint8_t level, float chassis_rpm, uint32_t now_ms)
{
    const uint32_t age = now_ms - yaw_state.start_ms;
    if (level != yaw_state.queued_spin || age >= yaw_spin.start_window_ms)
        yaw_state.start_lead_rpm = 0.0f;
    if (yaw_state.start_lead_rpm <= 0.0f) return 0.0f;

    // 左旋为正。实测增量接管后不再重复补偿，反馈抖动也不能重新放大前馈。
    const float remaining = yaw_spin.start_lead_rpm * (1.0f - (float)age / yaw_spin.start_window_ms);
    const float measured_rise = fmaxf(0.0f, chassis_rpm - yaw_state.start_chassis_rpm);
    yaw_state.start_lead_rpm = fminf(yaw_state.start_lead_rpm, fmaxf(0.0f, remaining - measured_rise));
    return yaw_state.start_lead_rpm;
}

// 返回 true 表示仍在减速或等待稳定。过零、接近停止或等待超时时锁定航向。
static bool update_release(YawRelease *release, float measured, uint32_t elapsed_ms)
{
    const float direction = copysignf(1.0f, release->from_rpm);
    const float speed = direction * measured;
    if (speed <= yaw_spin.lock_rate_rpm) return false;

    if (release->elapsed_ms == 0U)
    {
        release->from_rpm = direction * fminf(fabsf(release->from_rpm), speed);
        release->target_rpm = release->from_rpm;
    }
    release->elapsed_ms += elapsed_ms;
    const uint32_t age = release->elapsed_ms;
    if (age >= yaw_spin.release_ms + yaw_spin.settle_ms) return false;

    // 只允许沿原方向减速。实际转速先降下来时，目标也跟着降，不再回升。
    const float fraction = age < yaw_spin.release_ms ? 1.0f - (float)age / yaw_spin.release_ms : 0.0f;
    const float limit = fminf(speed, fabsf(release->target_rpm));
    release->target_rpm = direction * fminf(limit, fabsf(release->from_rpm) * fraction);
    return true;
}

static float world_target_rpm(float stick_rpm, float measured, bool spinning, uint32_t elapsed_ms)
{
    if (stick_rpm != 0.0f)
    {
        yaw_state.holding = false;
        yaw_state.release = (YawRelease){.from_rpm = spinning ? stick_rpm : 0.0f};
        return stick_rpm;
    }

    // 自旋时先减速再捕获航向，避免用松杆瞬间的旧角度把云台拉回去。
    if (spinning && yaw_state.release.from_rpm != 0.0f &&
        update_release(&yaw_state.release, measured, elapsed_ms))
        return yaw_state.release.target_rpm;

    // SC0 保留直接锁定，已锁定时切档沿用原航向。
    if (!yaw_state.holding)
    {
        yaw_state.release = (YawRelease){0};
        yaw_state.hold_yaw_deg = gimbal_attitude.yaw_deg;
        yaw_state.holding = true;
    }
    const float error_rad = remainderf(yaw_state.hold_yaw_deg - gimbal_attitude.yaw_deg, 360.0f) * RAD_PER_DEG;
    return fmaxf(-yaw_hold.max_rpm, fminf(yaw_hold.max_rpm, yaw_hold.kp * error_rad));
}

static float relative_target_rpm(float target, float measured, float chassis_rpm)
{
    const float trim = yaw_rate.kp * (target - measured);
    const float limited_trim = fmaxf(-yaw_rate.trim_max_rpm, fminf(yaw_rate.trim_max_rpm, trim));
    // 上面两项都在对地坐标系，转换成电机相对速度时才减去底盘转速。
    return target + limited_trim - chassis_rpm;
}

static float spin_motor_rpm(const YawFeedback *feedback, float dt)
{
    // 电机反馈按整数 rpm 量化，底盘与云台采样也不同步。保留本机 IMU 的即时变化，
    // 只平滑两种测速方式的差值，恒速时仍收敛到电机实测转速。
    const float imu_relative = gimbal_attitude.yaw_rate_dps / 6.0f - feedback->chassis_rpm;
    const float diff = feedback->rpm - imu_relative;
    const float tau_s = 0.010f;
    if (yaw_state.spin_filter_valid)
        yaw_state.spin_rate_diff_rpm += dt / (tau_s + dt) * (diff - yaw_state.spin_rate_diff_rpm);
    else
        yaw_state.spin_rate_diff_rpm = diff;
    yaw_state.spin_filter_valid = true;
    return imu_relative + yaw_state.spin_rate_diff_rpm;
}

static int16_t yaw_voltage(float proportional_error, float error_rpm, float dt, bool clear_integral)
{
    const float proportional = yaw_speed_pi.kp * proportional_error;
    if (clear_integral)
    {
        yaw_state.integral_voltage = 0.0f;
    }
    else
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
    if (!enabled)
    {
        // 仅已提交的遥控帧能改变 queued_spin。短暂丢样后不要把同一档误当成再次起转。
        yaw_state = (YawState){.ready = yaw_state.ready, .queued_spin = yaw_state.queued_spin};
        return 0;
    }
    const float dt = elapsed_ms * 0.001f;
    const float stick = stick_fraction(remote->channels[REMOTE_YAW]) * yaw_stick.max_rpm;
    const uint8_t level = spin_level(remote);
    if (level != 2U) yaw_state.spin_filter_valid = false;
    if (!stabilize)
    {
        yaw_state.holding = false;
        yaw_state.release = (YawRelease){0};
    }
    // SC0 三个运动通道回中时不累积速度误差，仍保持航向并补偿底盘转速。
    const bool follow_stop = stabilize && level == 0U && stick == 0.0f &&
                             stick_fraction(remote->channels[REMOTE_FORWARD]) == 0.0f &&
                             stick_fraction(remote->channels[REMOTE_STRAFE]) == 0.0f;
    const float measured = gimbal_attitude.yaw_rate_dps / 6.0f;
    const float world = stabilize ? world_target_rpm(stick, measured, level != 0U, elapsed_ms) : stick;
    const float target = stabilize ? relative_target_rpm(world, measured, feedback.chassis_rpm) : stick;
    const float motor_rpm = level == 2U ? spin_motor_rpm(&feedback, dt) : feedback.rpm;
    // 起转预补偿只作用于比例项，滤波和积分仍使用真实反馈。
    const float lead = spin_start_lead(level, feedback.chassis_rpm, check_ms);
    return yaw_voltage(target - motor_rpm - lead, target - feedback.rpm, dt,
                       follow_stop || (!stabilize && stick == 0.0f));
}

bool gimbal_yaw_control_is_ready(void)
{
    return yaw_state.ready;
}

void gimbal_yaw_control_reset_integral(void)
{
    yaw_state.integral_voltage = 0.0f;
}
