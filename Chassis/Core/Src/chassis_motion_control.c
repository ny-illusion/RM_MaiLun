/**
 * @file chassis_motion_control.c
 * @brief 根据遥控模式和反馈计算车身坐标系下的运动命令。
 * @board 底盘板
 * @vehicle_function 将遥控平移与旋转请求转换为四轮运动学使用的输入。
 * @inputs ChassisInput、ChassisGimbalFeedback 和本机毫秒计数。
 * @outputs 带模式与三轴轮速分量的 ChassisCommand、折回到单圈的角度。
 * @dependencies 底盘运动类型与 C 数学库。
 * @note SC0 跟随实际云台方向，SC1、SC2 自旋时也按云台方向平移。
 */
#include "chassis_motion_control.h"
#include <math.h>

#define CHASSIS_PI 3.14159265f
#define CHASSIS_TWO_PI 6.28318531f

static float ClampSymmetric(float value, float limit)  // 项目函数，在正负 limit 之间限制指令
{
    if (value > limit) return limit;
    if (value < -limit) return -limit;
    return value;
}

void ChassisControl_ApplySpinRamp1ms(ChassisSpinRamp *ramp, ChassisCommand *command)
{
    switch (command->mode)
    {
    case CHASSIS_ROTATE_LOW:
        ramp->step_rpm = CHASSIS_SPIN_RPM_LOW / CHASSIS_SPIN_LOW_RAMP_MS;
        break;
    case CHASSIS_ROTATE_HIGH:
        ramp->step_rpm = CHASSIS_SPIN_RPM_HIGH / CHASSIS_SPIN_HIGH_RAMP_MS;
        break;
    case CHASSIS_FOLLOW_GIMBAL:
        // 退出自旋时平滑接到实时跟随目标，平时 SC0 不限斜率。
        break;
    default:
        // 失能、反馈超时或无云台模式直接执行原命令，不保留自旋惯性。
        *ramp = (ChassisSpinRamp){0};
        return;
    }

    const float delta = command->wz_rpm - ramp->applied_rpm;
    if (ramp->step_rpm > 0.0f && fabsf(delta) > ramp->step_rpm)
        command->wz_rpm = ramp->applied_rpm + copysignf(ramp->step_rpm, delta);
    else if (command->mode == CHASSIS_FOLLOW_GIMBAL)
        ramp->step_rpm = 0.0f;
    ramp->applied_rpm = command->wz_rpm;
}

float ChassisControl_WrapAngle(float angle)  // 项目函数，将弧度折回 −π 至 +π
{
    angle = fmodf(angle, CHASSIS_TWO_PI);  // C 数学库，求浮点余数
    if (angle > CHASSIS_PI) angle -= CHASSIS_TWO_PI;
    if (angle < -CHASSIS_PI) angle += CHASSIS_TWO_PI;
    return angle;
}

void ChassisControl_Step(  // 项目函数，根据使能、SC 和云台方向计算底盘的三轴命令
    const ChassisInput *input,
    const ChassisGimbalFeedback *feedback,
    uint32_t now_ms,
    ChassisCommand *command)  // 项目函数，根据使能、SC 和云台方向计算底盘的三轴命令
{
    float yaw = 0.0f;
    *command = (ChassisCommand){0};
    if (!input->enabled) return;
    if (!isfinite(input->vx_rpm)) return;  // C 数学库，检查数值是否有限
    if (!isfinite(input->vy_rpm)) return;  // C 数学库，检查数值是否有限

    if (input->use_gimbal)
    {
        if (!feedback->valid) return;
        if (!isfinite(feedback->relative_yaw_rad)) return;  // C 数学库，检查数值是否有限
        if ((uint32_t)(now_ms - feedback->last_update_ms) > CHASSIS_GIMBAL_TIMEOUT_MS)
            return;
        yaw = ChassisControl_WrapAngle(feedback->relative_yaw_rad);  // 项目函数，将弧度折回 −π 至 +π
    }

    switch (input->spin)
    {
    case CHASSIS_SPIN_LOW:
        command->mode = CHASSIS_ROTATE_LOW;
        command->wz_rpm = CHASSIS_SPIN_RPM_LOW;
        break;
    case CHASSIS_SPIN_HIGH:
        command->mode = CHASSIS_ROTATE_HIGH;
        command->wz_rpm = CHASSIS_SPIN_RPM_HIGH;
        break;
    case CHASSIS_SPIN_OFF:

        if (input->use_gimbal)
        {
            if (!isfinite(input->yaw_target_rpm)) return;
            // yaw 已回绕到 ±π，退出自旋时沿最短方向对齐当前云台。
            command->mode = CHASSIS_FOLLOW_GIMBAL;
            if (input->yaw_target_rpm != 0.0f)
            {
                // 只在拨杆转向时预先跟随，允许相对角反馈抵消前馈，避免底盘超前。
                const float feedforward = CHASSIS_TURN_FF * input->yaw_target_rpm;
                command->wz_rpm = ClampSymmetric(CHASSIS_FOLLOW_KP * yaw + feedforward,
                                                 CHASSIS_TURN_RPM_MAX);
                break;
            }
            const float outside_deadband = fabsf(yaw) - CHASSIS_FOLLOW_DEADBAND_RAD;
            if (outside_deadband > 0.0f)
            {
                float turn_error = copysignf(outside_deadband, yaw);
                // 仅停车对齐的最后几度放缓纠偏，平移、手动转向和大角度跟随保持原增益。
                if (input->vx_rpm == 0.0f && input->vy_rpm == 0.0f &&
                    outside_deadband < CHASSIS_FOLLOW_TAPER_RAD)
                    turn_error *= outside_deadband / CHASSIS_FOLLOW_TAPER_RAD;
                command->wz_rpm = ClampSymmetric(CHASSIS_FOLLOW_KP * turn_error, CHASSIS_FOLLOW_RPM_MAX);  // 项目函数，在正负 limit 之间限制指令
            }
        }
        else
        {
            command->mode = CHASSIS_MANUAL;
        }
        break;
    default:
        return;
    }

    const float cos_yaw = cosf(yaw);  // C 数学库，弧度角的余弦
    const float sin_yaw = sinf(yaw);  // C 数学库，弧度角的正弦
    command->vx_rpm = input->vx_rpm * cos_yaw - input->vy_rpm * sin_yaw;  // 按云台相对角把平移指令投影到底盘坐标系
    command->vy_rpm = input->vx_rpm * sin_yaw + input->vy_rpm * cos_yaw;
}
