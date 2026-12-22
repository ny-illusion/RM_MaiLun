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
