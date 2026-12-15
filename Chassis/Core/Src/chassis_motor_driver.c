/**
 * @file chassis_motor_driver.c
 * @brief 接收 CAN2 电机反馈并计算和发送电机驱动指令。
 * @board 底盘板
 * @vehicle_function 根据四轮转速反馈和目标转速计算各轮电流。
 * @inputs CAN2 四轮反馈、期望转速、使能和控制周期。
 * @outputs 四轮电流帧。
 * @dependencies STM32 HAL CAN、CMSIS 中断接口、数学库。
 * @note CAN 接收回调写入轮速，TIM6 控制循环读取快照。
 */
#include "chassis_motor_driver.h"
#include "can.h"
#include <math.h>

typedef struct
{
    volatile int16_t rpm;
    int16_t cmd;  // 四轮速度环算出的电流指令
    float target;
    float err;
    float integ;  // 速度 PI 中已累计的输出分量
} ChassisWheelMotorState;
ChassisWheelMotorState motor[CHASSIS_WHEEL_COUNT];

#define MOTOR_PID_KP 5.0f
#define MOTOR_PID_KI 20.0f
#define MOTOR_OUTPUT_MAX 4000.0f  // 四轮电流指令绝对值上限
#define MOTOR_INTEGRAL_MAX 8000.0f  // 四轮速度 PI 的积分项限幅
#define MOTOR_FEEDBACK_DIR 1.0f

void ChassisMotor_Init(void)  // 项目函数，复位四轮反馈、积分和电流指令
{
    for (uint8_t i = 0; i < CHASSIS_WHEEL_COUNT; ++i)
    {
        motor[i].rpm = 0;
        motor[i].cmd = 0;
        motor[i].target = 0.0f;
        motor[i].err = 0.0f;
        motor[i].integ = 0.0f;
    }
}

void ChassisMotor_ReadCAN(const CAN_RxHeaderTypeDef *header, const uint8_t *data)  // 项目函数，读取 0x201～0x204 四轮转速
{
    if (header == 0 || data == 0) return;
    if (header->IDE != CAN_ID_STD) return;
    if (header->RTR != CAN_RTR_DATA) return;
    if (header->DLC != 8U) return;
    if (header->StdId < CHASSIS_MOTOR_CAN_RX_FIRST_ID) return;
    if (header->StdId > CHASSIS_MOTOR_CAN_RX_LAST_ID) return;
    uint8_t wheel_index = (uint8_t)(header->StdId - CHASSIS_MOTOR_CAN_RX_FIRST_ID);  // 四轮反馈 0x201～0x204 映射为下标 0～3
    motor[wheel_index].rpm = (int16_t)(((uint16_t)data[2] << 8) | data[3]);
}

void ChassisMotor_Update(const float target_rpm[CHASSIS_WHEEL_COUNT],  // 项目函数，用速度 PI 计算四轮电流并发送 0x200
                         uint8_t enabled, float dt_s)  // 项目函数，用速度 PI 计算四轮电流并发送 0x200
{
    int16_t rpm[CHASSIS_WHEEL_COUNT];
    uint32_t saved_primask = __get_PRIMASK();  // CMSIS 内核接口，保存当前中断屏蔽状态
    __disable_irq();  // CMSIS 内核接口，暂时屏蔽可屏蔽中断
    for (uint8_t i = 0; i < CHASSIS_WHEEL_COUNT; ++i)
        rpm[i] = motor[i].rpm;
    __set_PRIMASK(saved_primask);  // CMSIS 内核接口，恢复进入临界区前的中断状态

    uint8_t all_targets_zero = 1U;
    if (target_rpm == 0) enabled = 0;
    if (!isfinite(dt_s) || dt_s <= 0.0f) enabled = 0;  // C 数学库，检查数值是否有限
    if (target_rpm != 0)
    {
        for (uint8_t i = 0; i < CHASSIS_WHEEL_COUNT; ++i)
        {
            if (!isfinite(target_rpm[i])) enabled = 0;  // C 数学库，检查数值是否有限
            if (target_rpm[i] != 0.0f) all_targets_zero = 0U;
        }
    }
    for (uint8_t i = 0; i < CHASSIS_WHEEL_COUNT; ++i)
    {
        if (enabled)
        {
            motor[i].target = target_rpm[i];
            motor[i].err = motor[i].target - MOTOR_FEEDBACK_DIR * (float)rpm[i];
            float current_command = MOTOR_PID_KP * motor[i].err + motor[i].integ;  // 用当前积分估算输出，饱和时仅积累有助于退出饱和的误差
            if (all_targets_zero)
            {
                // 停车保留比例制动，清除旧积分。麦轮斜行时个别轮目标为零仍正常使用 PI。
                motor[i].integ = 0.0f;
            }
            else if ((current_command < MOTOR_OUTPUT_MAX || motor[i].err < 0.0f) &&
                     (current_command > -MOTOR_OUTPUT_MAX || motor[i].err > 0.0f))
            {
                motor[i].integ += MOTOR_PID_KI * motor[i].err * dt_s;
                if (motor[i].integ > MOTOR_INTEGRAL_MAX)
                    motor[i].integ = MOTOR_INTEGRAL_MAX;
                if (motor[i].integ < -MOTOR_INTEGRAL_MAX)
                    motor[i].integ = -MOTOR_INTEGRAL_MAX;
            }
            current_command = MOTOR_PID_KP * motor[i].err + motor[i].integ;
            if (current_command > MOTOR_OUTPUT_MAX) current_command = MOTOR_OUTPUT_MAX;
            if (current_command < -MOTOR_OUTPUT_MAX) current_command = -MOTOR_OUTPUT_MAX;
            motor[i].cmd = (int16_t)current_command;
        }
        else
        {
            motor[i].target = 0.0f;
            motor[i].err = 0.0f;
            motor[i].integ = 0.0f;
            motor[i].cmd = 0;
        }
    }
    uint8_t data[8] = {0};
    for (uint8_t i = 0; i < CHASSIS_WHEEL_COUNT; ++i)
    {
        int16_t current = motor[i].cmd;
        data[2U * i] = (uint8_t)((uint16_t)current >> 8);
        data[2U * i + 1U] = (uint8_t)((uint16_t)current & 0xFFU);
    }

    CAN_TxHeaderTypeDef header = {0};
    header.StdId = CHASSIS_MOTOR_CAN_TX_ID;  // 0x200 帧依次装入四个轮电机的电流
    header.IDE = CAN_ID_STD;
    header.RTR = CAN_RTR_DATA;
    header.DLC = 8;
    uint32_t mailbox;
    HAL_CAN_AddTxMessage(&hcan2, &header, data, &mailbox);  // HAL 库，将一帧交给硬件发送邮箱
}
