#pragma once

// 实车尺寸，单位 m。轴距和轮距在创建麦轮解算器时各取一半。
#define CHASSIS_WHEEL_RADIUS_M   0.127f
#define CHASSIS_WHEELBASE_M      0.400f
#define CHASSIS_TRACK_M          0.400f
#define CHASSIS_GEAR_RATIO       (3591.0f / 187.0f)  // M3508 P19 原厂减速箱

// 平移、自旋与单轮限速
struct SpeedParam_t
{
    float vx_mps_max{5.5404945f};     // 前后、左右满杆速度，m/s
    float wz_radps_max{5.1942136f};   // 小陀螺角速度，rad/s
    float motor_rpm_max{8000.0f};     // 单个电机转子转速上限，rpm
};

inline volatile SpeedParam_t speed_param{};
