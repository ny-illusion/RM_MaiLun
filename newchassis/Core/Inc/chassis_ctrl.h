/* chassis_ctrl.h */
#ifndef CHASSIS_CTRL_H
#define CHASSIS_CTRL_H

#include <stdint.h>
#include "chassis_types.h"
#include "robot_input.h"

#ifdef __cplusplus
extern "C" {
#endif

float chassis_wrap_angle (float angle);

//世界方向转换
void chassis_ctrl_step (const robot_input_t *input,
                        const gimbal_feedback_t *feedback,
                        uint32_t now_ms,
                        chassis_command_t *command);

#ifdef __cplusplus
}
#endif

#endif
