/**
 * @file chassis_control_loop.c
 * @brief 协调底盘定时控制、IMU 零偏校准和反馈快照。
 * @board 底盘板
 * @vehicle_function 每个 TIM6 周期更新 SD 指示灯和四轮电流命令。
 * @inputs 板间遥控快照、底盘角速度、yaw 编码器反馈和本机毫秒计数。
 * @outputs 底盘运动命令和四轮目标转速。
 * @dependencies 遥控输入、运动控制、四轮运动学、电机驱动、GPIO 与 CMSIS 中断接口。
 * @note 红绿灯显示遥控总使能，车轮的驱动条件另行判断。
 */
#include "chassis_control_loop.h"
#include "chassis_can_bus.h"
#include "chassis_motion_control.h"
#include "chassis_wheel_kinematics.h"
#include "chassis_remote_communication.h"
#include "chassis_remote_input.h"
#include "chassis_motor_driver.h"
#include "gpio.h"
#include "main.h"
#include <math.h>

#define APP_ROTOR_RPM_LIMIT 8000.0f  // 混控后的单轮转速上限，单位 rpm
#define CHASSIS_CONTROL_PERIOD_S 0.001f  // TIM6 底盘周期，单位 s
#define APP_IMU_YAW_DIR 1.0f  // 使 IMU 的正方向与底盘逆时针 yaw 一致
#define APP_IMU_BIAS_SAMPLES 200U  // 上电静止校零所需的成功采样数
#define APP_YAW_FEEDBACK_AGE_MS 20U  // 稳向要求 IMU 和 yaw 反馈均在此时限内，单位 ms

typedef struct
{
    float yaw_rpm;  // 底盘实测 yaw 角速度，单位 rpm
    uint32_t last_update_ms;  // 本板最近一次更新时间，单位 ms
    uint8_t valid;  // 反馈生产者已发布测量值，使用时另查时间戳
} ChassisGyroFeedback;
static volatile ChassisGyroFeedback gyro_feedback;
ChassisCommand chassis_command;
static ChassisSpinRamp spin_ramp;
static volatile ChassisGimbalFeedback gimbal_feedback;

void ChassisApp_SetGimbalFeedback(float relative_yaw_rad)  // 项目函数，保存 yaw 编码器相对角和本机接收时间
{
    uint32_t saved_primask = __get_PRIMASK();  // CMSIS 内核接口，保存当前中断屏蔽状态
    __disable_irq();  // CMSIS 内核接口，暂时屏蔽可屏蔽中断
    gimbal_feedback.relative_yaw_rad = relative_yaw_rad;
    gimbal_feedback.last_update_ms = HAL_GetTick();  // HAL 库，读取本板的毫秒计数
    gimbal_feedback.valid = (uint8_t)isfinite(relative_yaw_rad);  // C 数学库，检查数值是否有限
    __set_PRIMASK(saved_primask);  // CMSIS 内核接口，恢复进入临界区前的中断状态
}

void ChassisApp_SetGyroZ(float gyro_z_dps)  // 项目函数，用静止样本校零，将底盘 Z 轴角速度转换为 rpm
{
    static uint32_t sample_count;
    static float bias_sum_dps;
    static float bias_dps;
    if (sample_count < APP_IMU_BIAS_SAMPLES)  // 静止时收集成功的 Z 轴样本，估算上电零偏
    {
        bias_sum_dps += gyro_z_dps;
        sample_count++;
        if (sample_count < APP_IMU_BIAS_SAMPLES) return;  // 校零完成前暂不发布角速度
        bias_dps = bias_sum_dps / (float)APP_IMU_BIAS_SAMPLES;
    }

    const float yaw_rpm = APP_IMU_YAW_DIR * (gyro_z_dps - bias_dps) / 6.0f;  // 扣除零偏并统一方向，6 °/s 换算为 1 rpm
    const uint32_t sample_ms = HAL_GetTick();  // HAL 库，读取本板的毫秒计数
    const uint32_t saved_primask = __get_PRIMASK();  // CMSIS 内核接口，保存当前中断屏蔽状态
    __disable_irq();  // CMSIS 内核接口，暂时屏蔽可屏蔽中断
    gyro_feedback.yaw_rpm = yaw_rpm;
    gyro_feedback.last_update_ms = sample_ms;
    gyro_feedback.valid = 1U;
    __set_PRIMASK(saved_primask);  // CMSIS 内核接口，恢复进入临界区前的中断状态
}

static void update_sd_leds(uint8_t enabled)  // 项目函数，按有效遥控帧中的 SD 状态显示红绿灯
{
    HAL_GPIO_WritePin(GPIOH, GPIO_PIN_11, enabled ? GPIO_PIN_SET : GPIO_PIN_RESET);  // PH11 绿灯
    HAL_GPIO_WritePin(GPIOH, GPIO_PIN_12, enabled ? GPIO_PIN_RESET : GPIO_PIN_SET);  // PH12 红灯
}

void ChassisApp_Init(void)  // 项目函数，清零四轮控制状态并初始化指示灯
{
    spin_ramp = (ChassisSpinRamp){0};
    ChassisMotor_Init();  // 项目函数，复位四轮反馈、积分和电流指令
    update_sd_leds(0U);  // 等待第一帧有效遥控时显示红灯
}

void ChassisApp_Run1ms(void)  // 项目函数，读取遥控和反馈，计算并下发四轮命令
{
    float wheel_targets[CHASSIS_WHEEL_COUNT];

    RC_SBUS_Snapshot remote_snapshot;
    ChassisGimbalFeedback feedback;
    ChassisRemote_CopyData(&remote_snapshot);  // 项目函数，为 TIM6 复制同一帧的遥控通道和状态
    uint32_t saved_primask = __get_PRIMASK();  // CMSIS 内核接口，保存当前中断屏蔽状态
    __disable_irq();  // CMSIS 内核接口，暂时屏蔽可屏蔽中断
    feedback.relative_yaw_rad = gimbal_feedback.relative_yaw_rad;
    feedback.last_update_ms = gimbal_feedback.last_update_ms;
    feedback.valid = gimbal_feedback.valid;
    const ChassisGyroFeedback gyro = {
        .yaw_rpm = gyro_feedback.yaw_rpm,
        .last_update_ms = gyro_feedback.last_update_ms,
        .valid = gyro_feedback.valid,
    };
    __set_PRIMASK(saved_primask);  // CMSIS 内核接口，恢复进入临界区前的中断状态
    uint32_t now_ms = HAL_GetTick();  // HAL 库，读取本板的毫秒计数
    ChassisInput input = ChassisRemote_Read(&remote_snapshot, now_ms);  // 项目函数，用板间遥控快照计算平移、yaw、SC 档位及 SD 使能
    update_sd_leds(input.enabled);  // 与云台一致，遥控有效且 SD 拨上亮绿灯

    const uint8_t gyro_fresh = gyro.valid && now_ms - gyro.last_update_ms <= APP_YAW_FEEDBACK_AGE_MS;
    const uint8_t yaw_feedback_fresh = gyro_fresh && feedback.valid &&
                                       (uint32_t)(now_ms - feedback.last_update_ms) <= APP_YAW_FEEDBACK_AGE_MS;
    if ((input.use_gimbal && (!yaw_feedback_fresh || remote_snapshot.yaw_unavailable)) ||
        (input.spin != CHASSIS_SPIN_OFF && !input.use_gimbal))
    {
        input.enabled = 0U;
    }

    ChassisControl_Step(&input, &feedback, now_ms, &chassis_command);  // 项目函数，根据使能、SC 和云台方向计算底盘的三轴命令
    ChassisControl_ApplySpinRamp1ms(&spin_ramp, &chassis_command);
    const uint8_t drive_enabled = (chassis_command.mode != CHASSIS_ZERO_FORCE);
    ChassisControl_Mix(&chassis_command, APP_ROTOR_RPM_LIMIT, wheel_targets);  // 项目函数，分配四轮目标转速，超限时四轮同比缩放
    ChassisMotor_Update(wheel_targets, drive_enabled, CHASSIS_CONTROL_PERIOD_S);  // 项目函数，用速度 PI 计算四轮电流并发送 0x200
    // 等待云台校准期间也要上报角速度，云台收到后才能闭合稳向环。
    if (gyro_fresh) chassis_can_send_gyro(gyro.yaw_rpm, gyro.last_update_ms);
}
