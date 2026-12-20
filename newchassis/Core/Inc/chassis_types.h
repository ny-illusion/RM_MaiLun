#ifndef CHASSIS_TYPES_H
#define CHASSIS_TYPES_H

#include <stdint.h>

typedef enum
{
    CHASSIS_NULL = 0,              //失能
    CHASSIS_NO_GIMBAL = 1,         //无云台
    CHASSIS_FOLLOW_GIMBAL = 2,     //跟随云台
    CHASSIS_SPIN = 3               //自旋
} chassis_mode_t;

typedef struct
{
    float vx_mps;
    float vy_mps;
    float wz_radps;
    chassis_mode_t mode;
} chassis_command_t;

typedef struct
{
    float yaw_rel_rad;             // 云台偏航角
    uint32_t last_update_ms;
    uint8_t valid;
} gimbal_feedback_t;

#endif

