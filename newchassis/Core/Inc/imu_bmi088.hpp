#pragma once

#include <stdint.h>

#define IMU_SAMPLE_MS         5U
#define IMU_POWER_ON_MS     100U
#define IMU_PROBE_TIMEOUT_MS 10U
#define IMU_READ_TIMEOUT_MS   2U

// 调试器中查看 imu_debug。状态为 -1 表示尚未执行该次 SPI 操作
struct ImuDebug_t
{
    uint8_t id{};
    uint8_t range{0xFFU};
    int32_t id_status{-1};
    int32_t range_status{-1};
    int32_t read_status{-1};
    int16_t z_raw{};
    bool ready{};
};

extern volatile ImuDebug_t imu_debug;

// 上电后、调度器启动前调用一次。只有 ID 和量程均正确才允许采样。
bool imu_check();
// 每次调用只读一个样本，返回 true 时 dps 才有效。
bool imu_read_gyro_z(float& dps);
