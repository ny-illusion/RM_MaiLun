#include "imu_bmi088.hpp"
#include "spi.h"

volatile ImuDebug_t imu_debug;

// PA4 是加速度计片选，PB0 是陀螺仪片选。一次事务内保持 PB0 为低。
static HAL_StatusTypeDef gyro_read(uint8_t reg, uint8_t data[3], uint16_t length, uint32_t timeout_ms)
{
    uint8_t request[3] = {static_cast<uint8_t>(reg | 0x80U), 0, 0};

    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_RESET);

    HAL_StatusTypeDef status =
    HAL_SPI_TransmitReceive(&hspi1, &request[0], &data[0], length, timeout_ms);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_SET);
    return status;
}

bool imu_check()
{
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_SET);
    HAL_Delay(IMU_POWER_ON_MS);
    return imu_probe();
}

bool imu_probe()
{
    ++imu_debug.probe_attempts;
    imu_debug.ready = false;
    imu_debug.id = 0;
    imu_debug.range = 0xFFU;
    imu_debug.range_status = -1;
    imu_debug.read_status = -1;
    imu_debug.z_raw = 0;

    uint8_t data[3]{};
    imu_debug.id_status = gyro_read(0x00U, data, 2, IMU_PROBE_TIMEOUT_MS);
    if (imu_debug.id_status != HAL_OK) return false;
    imu_debug.id = data[1];
    if (imu_debug.id != 0x0FU) return false;

    imu_debug.range_status = gyro_read(0x0FU, data, 2, IMU_PROBE_TIMEOUT_MS);
    if (imu_debug.range_status != HAL_OK) return false;
    imu_debug.range = data[1];
    imu_debug.ready = (imu_debug.range == 0x00U);  // ±2000 °/s
    return imu_debug.ready;
}

bool imu_read_gyro_z(float& dps)
{
    if (!imu_debug.ready) return false;

    uint8_t data[3]{};
    imu_debug.read_status = gyro_read(0x06U, data, 3, IMU_READ_TIMEOUT_MS);
    if (imu_debug.read_status != HAL_OK) return false;

    // 地址占第一个字节，随后依次收到 Z 轴低字节、高字节。
    const int raw = (static_cast<int>(data[2]) << 8) | data[1];
    const int16_t counts = static_cast<int16_t>(raw >= 0x8000 ? raw - 0x10000 : raw);
    imu_debug.z_raw = counts;
    dps = counts * (2000.0f / 32768.0f);
    return true;
}
