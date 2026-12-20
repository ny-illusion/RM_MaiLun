#ifndef ROBOT_INPUT_H
#define ROBOT_INPUT_H

#include <stdint.h>

typedef enum
{
    INPUT_NONE = 0,
    INPUT_DBUS = 1,
    INPUT_KBM = 2
} input_mode_t;

typedef enum
{
    SPIN_OFF = 0,
    SPIN_ON = 1
} spin_mode_t;

typedef struct
{
    // 遥控区
    float move_x; //+1前进
    float move_y; //+1向左
    float move_z; //+1左转
    spin_mode_t spin_mode;
    uint8_t enable;
    // 1: use gimbal, 0: no use gimbal
    uint8_t use_gimbal;
    // 键鼠区
    float mouse_dx;
    float mouse_dy;
    uint16_t mouse_buttons; // 鼠标左右键
    uint16_t key_bits;
    // 控制源
    input_mode_t mode;
    uint8_t mode_valid;
} robot_input_t;

// 按键宏定义
#define KEY_W (1u << 0)
#define KEY_S (1u << 1)
#define KEY_A (1u << 2)
#define KEY_D (1u << 3)
#define KEY_SHIFT (1u << 4)
#define KEY_CTRL (1u << 5)
#define KEY_Q (1u << 6)
#define KEY_E (1u << 7)
#define MOUSE_L (1u << 0) // 与mouse_buttons配合
#define MOUSE_R (1u << 1)

#endif
