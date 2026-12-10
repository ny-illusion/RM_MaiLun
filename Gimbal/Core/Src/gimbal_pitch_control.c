/**
 * @file gimbal_pitch_control.c
 * @brief 使用 IMU 跟踪遥控给出的对地俯仰角，并限制机械行程。
 * @board 云台板
 * @vehicle_function 在 SD 使能期间用 CH2 控制俯仰角，松杆回到对地水平。
 * @inputs 对地俯仰角和角速度、编码器反馈、遥控状态。
 * @outputs CAN1 标准帧 0x2FF 的 5 号 GM6020 电压给定。
 * @dependencies gimbal_attitude.h、gimbal_can_bus.h、gimbal_remote_input.h、STM32F4 HAL。
 * @note 主循环每隔至少 5 ms 采样。收到首帧电机反馈后，只有遥控与反馈均有效且 SD 使能才输出闭环给定。
 */
#include "gimbal_pitch_control.h"

#include <math.h>
#include "gimbal_attitude.h"
#include "gimbal_can_bus.h"

#define PITCH_ENCODER_COUNTS    8192  // GM6020 单圈编码器计数
#define PITCH_LIMIT_MARGIN      24   // 距限位 48 到 24 个计数时逐步降幅，最后 24 个计数禁止继续靠近
#define PITCH_RAD_PER_DEG       0.0174532925f  // 每度对应的弧度数，用于计算重力补偿

typedef struct
{
    uint32_t period_ms;        // 两次俯仰控制之间的最短间隔，单位 ms
    uint32_t feedback_max_ms;  // 控制间隔和编码器反馈帧龄共用的上限，单位 ms
    float gravity_ramp_s;      // 使能后重力补偿从零升到设定值的时间，单位 s
} PitchTimingConfig;

static const PitchTimingConfig pitch_timing = {
    .period_ms = 5U,
    .feedback_max_ms = 20U,
    .gravity_ramp_s = 0.5f,
};

typedef struct
{
    float center;      // CH2 摇杆回中时的原始值
    float half_range;  // 从中位到满杆的原始值差
    float deadband;    // 中位死区占半量程的比例
} PitchStickConfig;

static const PitchStickConfig pitch_stick = {
    .center = 1024.0f,
    .half_range = 671.0f,
    .deadband = 0.05f,
};

volatile float pitch_target_deg;  // CH2 当前给出的对地目标角，单位 °

static float integral_voltage;  // 跨控制周期保留的积分给定
static float gravity_scale;  // 当前已加上的重力补偿比例，范围 0～1

// 编译时检查本机的连续行程，两个限位须按原始值递增排列，并留出两侧减速余量。
_Static_assert(PITCH_ENCODER_MAX < PITCH_ENCODER_COUNTS &&
               PITCH_ENCODER_MAX > PITCH_ENCODER_MIN + 2U * PITCH_LIMIT_MARGIN + 1U &&
               PITCH_ENCODER_MAX - PITCH_ENCODER_MIN < PITCH_ENCODER_COUNTS / 2,
               "Pitch encoder limits must be ordered within one turn");
// 电机方向为 0 时只采样和计算目标角，电压给定为零。
_Static_assert(PITCH_MOTOR_SIGN == -1 || PITCH_MOTOR_SIGN == 0 || PITCH_MOTOR_SIGN == 1,
               "Pitch motor direction must be -1, 0 or 1");

static float clamp(float value, float min, float max)  // 项目函数，将控制量夹在指定范围内
{
    return fmaxf(min, fminf(max, value));
}

static float pitch_target_from_stick(uint16_t raw)  // 项目函数，把 CH2 换算成相对水平的目标角
{
    const float stick = clamp(((float)raw - pitch_stick.center) / pitch_stick.half_range, -1.0f, 1.0f);
    // 扣除中位死区，再把剩余行程映射到 0～1，满杆仍能达到设定角度。
    const float magnitude = fmaxf(0.0f, fabsf(stick) - pitch_stick.deadband) /
                            (1.0f - pitch_stick.deadband);
    return copysignf(magnitude, stick) * PITCH_STICK_RANGE_DEG * PITCH_STICK_DIRECTION;
}

static int16_t calculate_pitch_voltage(uint16_t encoder, uint32_t elapsed_ms, bool enabled, float target_deg)  // 项目函数，结合对地误差和机械限位计算电压给定
{
    if (!enabled || PITCH_MOTOR_SIGN == 0)
    {
        integral_voltage = 0.0f;  // 退出使能时清除上次积累的角度误差补偿
        gravity_scale = 0.0f;  // 下次使能时从零恢复重力补偿
        return 0;
    }

    // 正给定对应编码器递增。只缩小继续朝相应限位运动的电压范围。
    const int32_t distance_to_lower = (int32_t)encoder - (int32_t)PITCH_ENCODER_MIN;
    const int32_t distance_to_upper = (int32_t)PITCH_ENCODER_MAX - (int32_t)encoder;
    const float min_voltage = -PITCH_VOLTAGE_LIMIT *
        clamp((float)(distance_to_lower - PITCH_LIMIT_MARGIN) / PITCH_LIMIT_MARGIN, 0.0f, 1.0f);
    const float max_voltage = PITCH_VOLTAGE_LIMIT *
        clamp((float)(distance_to_upper - PITCH_LIMIT_MARGIN) / PITCH_LIMIT_MARGIN, 0.0f, 1.0f); 

    const float dt = (float)elapsed_ms * 0.001f;  // 实际控制间隔由 ms 换算成 s
    const float tilt_deg = gimbal_attitude.pitch_deg - PITCH_IMU_LEVEL_DEG;  // 扣除水平标定值
    const float error = (target_deg - tilt_deg) * PITCH_MOTOR_SIGN;  // 用摇杆目标角减去实测对地俯仰
    // 比例项按角度误差产生恢复力，微分项用实测俯仰角速度增加阻尼。
    const float pd_voltage = pitch_pid.kp * error -
                             pitch_pid.kd * gimbal_attitude.pitch_rate_dps * PITCH_MOTOR_SIGN;
    const float next_integral = clamp(integral_voltage + pitch_pid.ki * error * dt,
                                      -PITCH_INTEGRAL_LIMIT, PITCH_INTEGRAL_LIMIT);
    // 重心偏后的力矩按水平附近的余弦模型估算，最终给定仍受机械限位和驱动上限限制。
    gravity_scale = fminf(1.0f, gravity_scale + dt / pitch_timing.gravity_ramp_s);
    const float gravity_voltage = gravity_scale * PITCH_GRAVITY_LEVEL_VOLTAGE *
                                  cosf(tilt_deg * PITCH_RAD_PER_DEG);
    const float request = pd_voltage + next_integral + gravity_voltage;
    const float output = clamp(request, min_voltage, max_voltage);
    // 限幅时只在误差能减小饱和程度的方向更新积分。
    if ((request - output) * error <= 0.0f)
        integral_voltage = next_integral;
    return (int16_t)output;
}

void gimbal_pitch_control_update(const RC_SBUS_Snapshot *remote, uint32_t sample_ms)
{
    static uint32_t last_sample_ms;
    const uint32_t elapsed_ms = sample_ms - last_sample_ms;
    if (elapsed_ms < pitch_timing.period_ms) return;
    last_sample_ms = sample_ms;

    // SD 关闭时仍采样 IMU。收到电机首帧后，才能按编码器行程计算可用电压。
    const bool attitude_valid = gimbal_attitude_update(elapsed_ms);//俯仰更新是否有效
    PitchMotorFeedback motor;
    if (!gimbal_can_read_pitch(&motor)) return;

    const uint32_t now_ms = HAL_GetTick();  // SPI 采样可能耗时，用当前时间判断遥控和电机反馈是否过期
    const bool feedback_valid = attitude_valid && elapsed_ms <= pitch_timing.feedback_max_ms &&
                                motor.encoder < PITCH_ENCODER_COUNTS &&
                                now_ms - motor.received_ms <= pitch_timing.feedback_max_ms;
    const bool enabled = feedback_valid && gimbal_remote_is_enabled(remote, now_ms);
    pitch_target_deg = enabled ? pitch_target_from_stick(remote->channels[REMOTE_PITCH]) : 0.0f;
    const int16_t voltage = calculate_pitch_voltage(motor.encoder, elapsed_ms, enabled, pitch_target_deg);
    gimbal_can_send_pitch_voltage(voltage);  // 项目函数，退出使能时提交零给定
}
