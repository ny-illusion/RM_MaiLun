#include "chassis_ctrl.hpp"
#include "chassis_debug.hpp"
#include "chassis_config.hpp"
#include "chassis_types.hpp"
#include <algorithm>
#include <cmath>

#define CHASSIS_TWO_PI_F                    6.28318531f

static bool valid_param(float value)
{
    return std::isfinite(value) && value >= 0.0f;
}

float chassis_wrap_angle(float angle)
{
    angle = std::fmod(angle, CHASSIS_TWO_PI_F);
    if (angle > CHASSIS_TWO_PI_F * 0.5f) {angle -= CHASSIS_TWO_PI_F;}
    if (angle < -CHASSIS_TWO_PI_F * 0.5f) {angle += CHASSIS_TWO_PI_F;}
    return angle;
}

struct FollowDampState_t
{
    bool has_last;
    std::uint32_t last_ms;
    float last_yaw;
    bool spin_return;
};
static FollowDampState_t follow_damp{};
static void follow_damp_reset() { follow_damp = FollowDampState_t{}; }

void chassis_ctrl_step(const robot_input_t* input,
                       const gimbal_feedback_t* feedback,
                       std::uint32_t now_ms,
                       chassis_command_t* command)
{
    ++dbg_ctrl_cycle;

    // 下面的 dbg_ 变量就是原来的局部变量 yaw、vx、vy、turn_error、damp。
    // 每个周期先清零再使用，任何提前返回都不会留下上一个周期的旧值。
    dbg_vx_world = 0.0f;
    dbg_vy_world = 0.0f;
    dbg_yaw_rel = 0.0f;
    dbg_turn_error = 0.0f;
    dbg_follow_damp = 0.0f;
    volatile float& yaw = dbg_yaw_rel;

    *command = chassis_command_t{};
    if (input->enable == 0U) {follow_damp_reset(); return;}
    if (!std::isfinite(input->move_x) || !std::isfinite(input->move_y)) {return;}

    const float speed_max = speed_param.vx_mps_max;
    if (!valid_param(speed_max)) {return;}
    dbg_vx_world = input->move_x * speed_max;
    dbg_vy_world = input->move_y * speed_max;

    if (input->use_gimbal != 0U)
    {
        const std::uint32_t timeout_ms = follow_param.gimbal_timeout_ms;
        if (!feedback->valid || !std::isfinite(feedback->yaw_rel_rad) ||
            timeout_ms == 0U || now_ms - feedback->last_update_ms > timeout_ms)
        {
            return;
        }
        yaw = chassis_wrap_angle(feedback->yaw_rel_rad);
    }

    switch (input->spin_mode)
    {
    case SPIN_OFF:
        if(input->use_gimbal != 0U)
        {
            const float kp = follow_param.follow_kp;
            const float kd = follow_param.follow_kd;
            const float limit = follow_param.follow_max;
            const float deadband = follow_param.follow_deadband_rad;
            const float taper = follow_param.follow_taper_rad;
            if (!valid_param(kp) || !valid_param(kd) || !valid_param(limit) ||
                !valid_param(deadband) || !valid_param(taper))
            {
                return;
            }
            const bool stick_centered = (input->move_z == 0.0f);
            command->mode = CHASSIS_FOLLOW_GIMBAL;

            // 自旋退出后沿原方向回正；玩家接管或已回到死区（对齐完成）才退出顺向模式。
            if (follow_damp.spin_return &&
                (!stick_centered || input->move_x != 0.0f || input->move_y != 0.0f ||
                 std::fabs(yaw) <= deadband))
            {
                follow_damp.spin_return = false;
            }
            // 顺向剩余角映射到 [0, 2π)，恒正，指令方向与原自旋一致。
            const float err = follow_damp.spin_return
                              ? (yaw < 0.0f ? yaw + CHASSIS_TWO_PI_F : yaw)
                              : yaw;
            const float outside_deadband = std::fabs(err) - deadband;

            if(outside_deadband > 0.0f)
            {
                dbg_turn_error = stick_centered ? std::copysign(outside_deadband, err) : err;

                if(stick_centered && input->move_x == 0.0f && input->move_y == 0.0f &&
                    outside_deadband < taper)
                {
                    dbg_turn_error *= outside_deadband / taper;
                }

                if (follow_damp.has_last && now_ms > follow_damp.last_ms)
                {
                    const float dyaw = chassis_wrap_angle(yaw - follow_damp.last_yaw);
                    const float fdt = (float)(now_ms - follow_damp.last_ms) * 0.001f;
                    dbg_follow_damp = kd * dyaw / fdt;
                }
                follow_damp.has_last = true;
                follow_damp.last_ms = now_ms;
                follow_damp.last_yaw = yaw;

                command->wz_radps = std::clamp(kp * dbg_turn_error + dbg_follow_damp, -limit, limit);
            }
        }
        else
        {
            command->mode = CHASSIS_NO_GIMBAL;
            follow_damp_reset();
        }

        break;

    case SPIN_ON:
    {
        const float spin = speed_param.wz_radps_max;
        if (!valid_param(spin)) {return;}
        command->mode = CHASSIS_SPIN;
        command->wz_radps = spin;
        follow_damp_reset();
        follow_damp.spin_return = true;
        break;
    }

    default:
        return;
    }

    const float cos_yaw = std::cos(yaw);
    const float sin_yaw = std::sin(yaw);
    command->vx_mps = dbg_vx_world * cos_yaw - dbg_vy_world * sin_yaw;
    command->vy_mps = dbg_vx_world * sin_yaw + dbg_vy_world * cos_yaw;
}