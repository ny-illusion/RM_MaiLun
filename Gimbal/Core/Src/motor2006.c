/**
 * @file motor2006.c
 * @brief 根据 SA 和实测转速控制 7 号 M2006 的起动与制动。
 * @board 云台板
 * @vehicle_function SD 使能时，SA 运行档按目标转速驱动电机，退出运行档时主动制动。
 * @inputs SBUS 下标 6、SD 总使能和 C610 的 0x207 反馈。
 * @outputs 有符号转矩电流给定，1000 对应 1 A。
 * @dependencies motor2006.h、遥控输入模块、STM32 HAL 和 CMSIS 中断接口。
 * @note 每 10 ms 在云台板本地更新一次电流给定。
 */
#include "motor2006.h"
#include "gimbal_can_bus.h"

#define SA_CHANNEL        6U     // SA 对应 CH7，即 SBUS 数组下标 6
#define SA_ON_THRESHOLD   1400U  // SA 通道高于此值时进入运行档
#define FEEDBACK_MAX_MS   20U    // 转速反馈的最大帧龄，也是允许更新积分的最大周期间隔，单位 ms

static const struct
{
    float run_rpm;         // 电机转子目标转速，正负号决定运行方向，单位 rpm
    float kp;              // 转速误差到电流给定的比例增益
    float ki;              // 运行时补偿负载引起的转速偏差
    float current_limit;   // 起动和制动共用的电流限幅，4000 对应 4 A
    int16_t stop_band_rpm; // 停车时进入此范围即撤去制动
} speed_control = { .run_rpm = -1500.0f, .kp = 4.0f, .ki = 3.0f,
                    .current_limit = 5000.0f, .stop_band_rpm = 12 };

static volatile struct
{
    int16_t rpm;           // 转子实测转速，符号表示方向，单位 rpm
    uint32_t received_ms;  // 最近收到有效转速帧的本机时间，单位 ms
    bool seen;             // 收到第一帧有效反馈后置位
} feedback;

void Motor2006_ReadFeedback(const uint8_t data[8])  // 项目函数，在 CAN1 接收中断中记录 C610 转速
{
    feedback.rpm = (int16_t)(((uint16_t)data[2] << 8) | data[3]);  // 有符号转速，高字节在前
    feedback.received_ms = HAL_GetTick();  // HAL 库，记录本帧到达时间
    feedback.seen = true;
}

static float limit_current(float current)  // 项目函数，将正反两个方向的电流给定限制在设定范围内
{
    if (current > speed_control.current_limit) return speed_control.current_limit;
    if (current < -speed_control.current_limit) return -speed_control.current_limit;
    return current;
}

int16_t Motor2006_Current(const RC_SBUS_Snapshot *remote)  // 项目函数，根据遥控状态和实测转速计算电流给定
{
    static float integral;    // 速度环跨周期保留的积分电流给定
    static uint32_t last_ms;  // 上次控制计算的本机时间，单位 ms
    const uint32_t irq = __get_PRIMASK();  // CMSIS 内核接口，保存当前中断屏蔽状态
    __disable_irq();  // 复制同一帧的转速和时间戳，防止 CAN 中断在中途更新
    const int16_t rpm = feedback.rpm;
    const uint32_t received_ms = feedback.received_ms;
    const bool seen = feedback.seen;
    __set_PRIMASK(irq);  // CMSIS 内核接口，恢复进入临界区前的中断状态

    const uint32_t now = HAL_GetTick();
    const uint32_t elapsed_ms = now - last_ms;
    last_ms = now;
    // 首帧未到、反馈过期、遥控失联或 SD 关闭时清除积分，输出零电流。
    if (!seen || now - received_ms > FEEDBACK_MAX_MS ||
        !gimbal_remote_is_enabled(remote, now))
    {
        integral = 0.0f;
        return 0;
    }

    if (remote->channels[SA_CHANNEL] <= SA_ON_THRESHOLD)
    {
        integral = 0.0f;  // 退出运行档，清除运行期间积累的电流给定
        if (rpm >= -speed_control.stop_band_rpm && rpm <= speed_control.stop_band_rpm) return 0;  // 接近静止时撤去制动
        return (int16_t)limit_current(-speed_control.kp * rpm);  // SA 关闭，用反向转矩制动
    }

    const float error = speed_control.run_rpm - rpm;  // 目标和反馈使用同一转向约定，负目标对应反向运行
    const float proportional = speed_control.kp * error;
    if (elapsed_ms <= FEEDBACK_MAX_MS)  // 按实际间隔积分，间隔过长时沿用上次积分值
    {
        const float candidate = limit_current(integral + speed_control.ki * error * (0.001f * elapsed_ms));
        const float request = proportional + candidate;
        // 输出已限幅时，仅在误差有助于退出饱和时更新积分。
        if ((request - limit_current(request)) * error <= 0.0f) integral = candidate;
    }
    return (int16_t)limit_current(proportional + integral);
}

void Motor2006_Update(const RC_SBUS_Snapshot *remote, uint32_t now_ms)
{
    static uint32_t last_update_ms;
    if (now_ms - last_update_ms < 10U) return;
    last_update_ms = now_ms;
    gimbal_can_send_motor2006_current(Motor2006_Current(remote));
}
