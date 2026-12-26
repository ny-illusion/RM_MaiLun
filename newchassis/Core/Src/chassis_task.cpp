#include "app_entry.h"
#include "chassis_config.hpp"
#include "chassis_debug.hpp"
#include "chassis_ctrl.hpp"
#include "chassis_mix.hpp"
#include "dbus_provider.hpp"
#include "dbus_unpack.hpp"
#include "gimbal_feedback.hpp"
#include "gyro_can.hpp"
#include "gyro_feedback.hpp"
#include "motor_can.hpp"
#include "main.h"
#include "FreeRTOS.h"
#include "task.h"
#include <cmath>

void app_chassis_task(void*)
{
    // 仅在任务启动或调试器修改转速上限时重建解算器。
    MailunConfig_t config{
        CHASSIS_WHEEL_RADIUS_M,
        CHASSIS_WHEELBASE_M / 2.0f,
        CHASSIS_TRACK_M / 2.0f,
        CHASSIS_GEAR_RATIO,
        speed_param.motor_rpm_max
    };
    Mailunsolve mixer(config);
    TickType_t last_wake = xTaskGetTickCount();

    for (;;)
    {
        // 1. 复制遥控、云台和陀螺仪反馈，再读与反馈时间戳相同的 HAL 时钟。
        dbus_snapshot_t remote{};
        gimbal_feedback_t gimbal{};
        gyro_feedback_t gyro{};
        dbus_unpack_copy(&remote);
        gimbal_feedback_get(&gimbal);
        gyro_feedback_get(&gyro);
        const uint32_t now_ms = HAL_GetTick();

        // 2. 遥控失联、校零未完成、反馈过期或云台未就绪时失能。
        // 这三个变量定义成全局，调试器可以边运行边看。
        robot_input_t& input = chassis_input;
        dbus_provider_read(&input, remote, now_ms);
        if (!gyro.valid || !std::isfinite(gyro.wz_gyro_radps) ||
            now_ms - gyro.last_update_ms > GYRO_TIMEOUT_MS || !remote.yaw_ready ||
            (input.spin_mode == SPIN_ON && !input.use_gimbal))
        {
            input.enable = 0U;
        }

        #if defined(GPIOH)
        const bool sd_enabled = input.enable != 0U;

        // 绿灯
        HAL_GPIO_WritePin(GPIOH, GPIO_PIN_11,
                  sd_enabled ? GPIO_PIN_SET : GPIO_PIN_RESET);

        // 红灯
        HAL_GPIO_WritePin(GPIOH, GPIO_PIN_12,
                  sd_enabled ? GPIO_PIN_RESET : GPIO_PIN_SET);
        #endif

        // 3. 模式判断、坐标变换和麦轮解算。
        chassis_command_t& command = chassis_command;
        MotorTargets_t& targets = chassis_targets;
        chassis_ctrl_step(&input, &gimbal, now_ms, &command);
        const float rpm_limit = speed_param.motor_rpm_max;
        if (rpm_limit != config.motor_rpm_max)
        {
            config.motor_rpm_max = rpm_limit;
            mixer = Mailunsolve(config);
        }
        mixer.solve(command, targets);

        // 4. 错过控制周期时不连续补发指令，本轮清积分并发零电流。
        const TickType_t tick = xTaskGetTickCount();
        if (tick != last_wake)
        {
            last_wake = tick;
            targets = {};
        }
        motor_can_update_1ms(targets);  // 速度环和 CAN2 0x200 发送

        // 5. 云台等待 0x303 才能就绪。底盘失能时也要上报，函数内部过滤过期和重复帧。
        gyro_can_send(gyro);
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(1));
    }
}