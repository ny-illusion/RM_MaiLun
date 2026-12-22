#pragma once

#ifdef __cplusplus
extern "C" {
#endif

void app_init(void);
void app_imu_task(void* argument);
void app_chassis_task(void* argument);

#ifdef __cplusplus
}
#endif
