/**
 * @file motor2006.c
 * @brief 根据 SH 和实测转速控制 7 号 M2006。
 * @board 云台板
 * @vehicle_function SD 使能且反馈有效时，按住 SH 运行，松开 SH 后反向电流制动至接近静止。
 * @inputs SBUS 下标 6、SD 总使能和 C610 的 0x207 反馈。
 * @outputs 有符号转矩电流给定，1000 对应 1 A。
 * @dependencies motor2006.h、遥控输入模块、STM32 HAL 和 CMSIS 中断接口。
 * @note 每 10 ms 在云台板本地更新一次电流给定。
 */
#include "motor2006.h"
#include "gimbal_can_bus.h"

#define SH_CHANNEL        6U     // 遥控器将 SH 映射到 CH7，即 ch[6]
#define SH_ON_THRESHOLD   1400U  // 实测按住约 1695，松开约 353
#define FEEDBACK_MAX_MS   20U    // 转速反馈的最大帧龄，也是允许更新积分的最大周期间隔，单位 ms

static const struct
{
    float run_rpm;         // 电机转子目标转速，正负号决定运行方向，单位 rpm
    float kp;              // 转速误差到电流给定的比例增益
    float ki;              // 运行时补偿负载引起的转速偏差
    float current_limit;   // 运行与制动共用的电流限幅，5000 对应 5 A
    int16_t stop_band_rpm; // 转速绝对值不超过此值时撤去制动电流
} speed_control = { .run_rpm = -1500.0f, .kp = 4.0f, .ki = 3.0f,
                    .current_limit = 5000.0f, .stop_band_rpm = 12 };

static volatile struct
{
    int16_t rpm;           // 转子实测转速，符号表示方向，单位 rpm
    int16_t current_raw;   // C610 反馈 D4、D5 的原始值
    uint32_t received_ms;  // 最近收到有效转速帧的本机时间，单位 ms
    bool seen;             // 收到第一帧有效反馈后置位
} feedback;

typedef enum
{
    M2006_WAIT_FEEDBACK,
    M2006_FEEDBACK_TIMEOUT,
    M2006_REMOTE_OFFLINE,
    M2006_SD_OFF,
    M2006_SH_OFF,
    M2006_SPEED_CONTROL,
    M2006_BRAKING
} Motor2006State;

// Live Watch 展开 motor2006_debug。接收中断仅写帧统计，主循环记录每次控制的输入和输出。
static volatile struct
{
    Motor2006State state;
    uint32_t frame_count;     // C610 有效反馈帧数
    uint32_t pitch_frame_count;  // 对照 CAN1 上的 Pitch 计数，M2006 的反馈来自 CAN2
    uint32_t first_rx_ms;     // 开机后第一帧 C610 反馈的到达时间
    uint32_t age_ms;          // 未收到首帧时为开机至今的毫秒数
    uint32_t gap_count;       // 恢复收帧时统计超过反馈时限的间隔，不计上电等待首帧
    uint32_t last_gap_ms;
    uint32_t pitch_frames_in_last_gap;  // 同一间隔内 CAN1 收到的 Pitch 帧数
    uint16_t sh;
    uint16_t sd;
    int16_t rpm;
    int16_t current_raw;
    int16_t current_cmd;
    bool tx_queued;           // 仅代表本轮成功提交到发送邮箱
    uint32_t tx_fail_count;
} motor2006_debug;

void Motor2006_ReadFeedback(const uint8_t data[8])  // 项目函数，在 CAN2 接收中断中记录 C610 转速
{
    static uint32_t previous_pitch_count;
    const uint32_t now = HAL_GetTick();
    const uint32_t pitch_count = pitch_motor_feedback.frame_count;
    const uint32_t gap = now - feedback.received_ms;
    if (!feedback.seen)
    {
        motor2006_debug.first_rx_ms = now;
    }
    else if (gap > FEEDBACK_MAX_MS)
    {
        motor2006_debug.last_gap_ms = gap;
        motor2006_debug.pitch_frames_in_last_gap = pitch_count - previous_pitch_count;
        ++motor2006_debug.gap_count;
    }
    previous_pitch_count = pitch_count;
    ++motor2006_debug.frame_count;
    feedback.rpm = (int16_t)(((uint16_t)data[2] << 8) | data[3]);  // 有符号转速，高字节在前
    feedback.current_raw = (int16_t)(((uint16_t)data[4] << 8) | data[5]);
    feedback.received_ms = now;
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
    const int16_t current_raw = feedback.current_raw;
    const uint32_t received_ms = feedback.received_ms;
    const bool seen = feedback.seen;
    __set_PRIMASK(irq);  // CMSIS 内核接口，恢复进入临界区前的中断状态

    const uint32_t now = HAL_GetTick();
    const uint32_t elapsed_ms = now - last_ms;
    last_ms = now;
    const uint32_t age_ms = now - received_ms;
    motor2006_debug.age_ms = age_ms;
    motor2006_debug.pitch_frame_count = pitch_motor_feedback.frame_count;
    motor2006_debug.sh = remote->channels[SH_CHANNEL];
    motor2006_debug.sd = remote->channels[REMOTE_SD];
    motor2006_debug.rpm = rpm;
    motor2006_debug.current_raw = current_raw;

    // 首帧未到、反馈过期、遥控失联或 SD 关闭时清除积分，输出零电流。
    if (!seen || age_ms > FEEDBACK_MAX_MS || !gimbal_remote_is_enabled(remote, now))
    {
        if (!seen) motor2006_debug.state = M2006_WAIT_FEEDBACK;
        else if (age_ms > FEEDBACK_MAX_MS) motor2006_debug.state = M2006_FEEDBACK_TIMEOUT;
        else if (!gimbal_remote_is_online(remote, now)) motor2006_debug.state = M2006_REMOTE_OFFLINE;
        else motor2006_debug.state = M2006_SD_OFF;
        integral = 0.0f;
        return 0;
    }

    if (remote->channels[SH_CHANNEL] <= SH_ON_THRESHOLD)
    {
        integral = 0.0f;
        if (rpm >= -speed_control.stop_band_rpm && rpm <= speed_control.stop_band_rpm)
        {
            motor2006_debug.state = M2006_SH_OFF;
            return 0;
        }
        // 以零转速为目标，只用比例项施加与实测转向相反的电流。
        motor2006_debug.state = M2006_BRAKING;
        return (int16_t)limit_current(-speed_control.kp * rpm);
    }

    motor2006_debug.state = M2006_SPEED_CONTROL;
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
    const int16_t current = Motor2006_Current(remote);
    const bool queued = gimbal_can_send_motor2006_current(current);
    motor2006_debug.current_cmd = current;
    motor2006_debug.tx_queued = queued;
    if (!queued) ++motor2006_debug.tx_fail_count;
}
