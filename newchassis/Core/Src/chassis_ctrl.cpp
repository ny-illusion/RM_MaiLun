#include "chassis_ctrl.h"
#include "chassis_types.h"
#include <math.h>
#include <algorithm>
#define CHASSIS_TWO_PI_F                    6.28318531f

#define CHASSIS_VX_MPS_MAX                  0.00f// m/s
#define CHASSIS_WZ_RADPS_MAX                0.00f// rad/s
#define CHASSIS_FOLLOW_KP                   0.00f// kp
#define CHASSIS_FOLLOW_MAX                   0.00f
#define CHASSIS_GIMBAL_TIMEOUT_MS           100U
#define CHASSIS_FOLLOW_READBAND_RAD         0.17453293f
#define CHASSIS_FOLLOW_TAPER_RAD    0.070f  


float chassis_wrap_angle(float angle)
{
    angle = fmodf(angle, CHASSIS_TWO_PI_F);
    if (angle > CHASSIS_TWO_PI_F * 0.5f) {angle -= CHASSIS_TWO_PI_F;}
    if (angle < -CHASSIS_TWO_PI_F * 0.5f) {angle += CHASSIS_TWO_PI_F;}
    return angle;
}

void chassis_ctrl_step(const robot_input_t *input, 
                       const gimbal_feedback_t *feedback,
                       uint32_t now_ms,
                       chassis_command_t *command)
{
    float yaw = 0.0f;
    float vx;
    float vy;

    *command = chassis_command_t{};
    if (input->enable == 0U) {return;}
    if (!isfinite(input->move_x) || !isfinite(input->move_y)) {return;} 

    vx = input->move_x * CHASSIS_VX_MPS_MAX;
    vy = input->move_y * CHASSIS_VX_MPS_MAX;

    if (input->use_gimbal != 0U)
    {
        if(feedback->valid == 0U)
        {return;}
        if(!isfinite(feedback->yaw_rel_rad))
        {return;}
        if((uint32_t)(now_ms - feedback->last_update_ms) > CHASSIS_GIMBAL_TIMEOUT_MS)
        {return;}
        yaw = chassis_wrap_angle(feedback->yaw_rel_rad);
    }

    switch (input->spin_mode)
    {
    case SPIN_OFF:
        if(input->use_gimbal != 0U)
        {
            const uint8_t stick_centered = (input->move_z == 0.0f);
            command->mode = CHASSIS_FOLLOW_GIMBAL;
            const float outside_deadband = fabsf(yaw) - CHASSIS_FOLLOW_READBAND_RAD;

            if(outside_deadband > 0.0f)
            {
                float turn_error = stick_centered ?  copysignf(outside_deadband, yaw) : yaw;

                if(stick_centered && input->move_x == 0.0f && input->move_y == 0.0f &&
                    outside_deadband < CHASSIS_FOLLOW_TAPER_RAD)
                {
                    turn_error *= outside_deadband / CHASSIS_FOLLOW_TAPER_RAD;
                }

                command->wz_radps = std::clamp(CHASSIS_FOLLOW_KP * turn_error, -CHASSIS_FOLLOW_MAX, CHASSIS_FOLLOW_MAX);
            }

        }
        else
        {
            command->mode = CHASSIS_NO_GIMBAL;
        }

        break;

    case SPIN_ON:
        command->mode = CHASSIS_SPIN;
        command->wz_radps = CHASSIS_WZ_RADPS_MAX;
        break;

    default:
        return;
    }

    const float cos_yaw = cosf(yaw);
    const float sin_yaw = sinf(yaw);
    command->vx_mps = vx * cos_yaw - vy * sin_yaw;
    command->vy_mps = vx * sin_yaw + vy * cos_yaw;
}