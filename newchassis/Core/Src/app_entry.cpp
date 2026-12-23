#include "app_entry.h"
#include "can_bus.hpp"
#include "gyro_feedback.hpp"
#include "imu_bmi088.hpp"
#include "FreeRTOS.h"
#include "task.h"

void app_init(void)
{
    imu_check();
    can_bus_start();
}

void app_imu_task(void*)
{
    TickType_t last_wake = xTaskGetTickCount();
    // 上电首探失败时只让 IMU 任务等待，校零完成前底盘保持失能。
    while (!imu_debug.ready)
    {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(IMU_RETRY_MS));
        imu_probe();
        last_wake = xTaskGetTickCount();  // SPI 超时后也不补跑丢失的采样周期
    }

    for (;;)
    {
        float dps{};
        if (imu_read_gyro_z(dps))
        {
            gyro_feedback_update(dps);
        }
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(IMU_SAMPLE_MS));
    }
}
