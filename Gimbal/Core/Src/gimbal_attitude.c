/**
 * @file gimbal_attitude.c
 * @brief 轮询 BMI088，解算俯仰角和对地相对航向。
 * @board 云台板
 * @vehicle_function 为 Pitch 和 Yaw 提供同一时刻的角度和角速度反馈。
 * @inputs BMI088 三轴加速度、三轴角速度和实际采样间隔。
 * @outputs 两轴角度、角速度、采样时刻和有效标志。
 * @dependencies spi.h、STM32F4 HAL、C 数学库。
 * @note 板子随俯仰轴一起转动，按板载 X 轴对应机械俯仰轴换算。
 */
#include "gimbal_attitude.h"

#include <math.h>
#include <string.h>
#include "spi.h"

#define BMI088_ACCEL_CS GPIOA, GPIO_PIN_4  // PA4 为加速度计片选，低电平有效
#define BMI088_GYRO_CS  GPIOB, GPIO_PIN_0  // PB0 为陀螺仪片选，低电平有效
#define BMI088_SPI_TIMEOUT_MS 2U  // 每次 SPI 事务的最长等待时间，单位 ms
#define BMI088_XYZ_BYTES 6U  // 三轴，每轴低字节和高字节各一字节
#define BMI088_ACCEL_1G_COUNTS (32768.0f / 3.0f)  // 加速度计量程 ±3 g
#define BMI088_GYRO_DPS_PER_COUNT (2000.0f / 32768.0f)  // 陀螺仪量程 ±2000 °/s
#define IMU_CALIBRATION_SAMPLES 200U  // 5 ms 轮询时需要约 1 秒静止样本
#define IMU_ACCEL_CORRECTION_S 0.5f  // 加速度计校正重力方向的时间常数
#define SPIN_ACCEL_CORRECTION_S 2.0f  // 起转时放慢校正，防止逐渐增大的水平加速度被当作倾角
#define SPIN_ACCEL_MAX_ERROR_DEG 3.0f  // 自旋中允许加速度方向偏离陀螺仪预测的最大角度
#define DEG_PER_RAD 57.2957795f  // 每弧度对应的角度数

typedef struct
{
    float accel_g[3];   // 板载 X、Y、Z 轴加速度，单位 g
    float gyro_dps[3];  // 三轴陀螺仪读数，尚未扣除零偏，单位 °/s
} ImuSample;

typedef struct
{
    uint16_t samples;   // 已累计的连续静止样本数
    float bias_dps[3];  // 这些样本的三轴角速度均值，单位 °/s
} GyroCalibration;

volatile ImuStatus imu_status;
volatile GimbalAttitude gimbal_attitude;
static ImuSample imu_sample;  // 最近一次成功读取的 BMI088 采样
static GyroCalibration gyro_calibration;
static float up_vector[3];  // 世界向上方向在 IMU 坐标系中的单位向量

static bool bmi088_transfer(GPIO_TypeDef *port, uint16_t pin, uint8_t *tx, uint8_t *rx, uint16_t size)  // 项目函数，用指定片选完成一次 SPI 收发
{
    HAL_GPIO_WritePin(port, pin, GPIO_PIN_RESET);  // HAL 库，拉低片选
    // HAL 库，在片选有效期间通过 SPI1 同步收发。
    const HAL_StatusTypeDef status = HAL_SPI_TransmitReceive(&hspi1, tx, rx, size, BMI088_SPI_TIMEOUT_MS);
    HAL_GPIO_WritePin(port, pin, GPIO_PIN_SET);  // HAL 库，事务结束后释放片选
    return status == HAL_OK;
}

static bool bmi088_read_registers(GPIO_TypeDef *port, uint16_t pin, uint8_t address, uint8_t *data, uint16_t size)  // 项目函数，读取单个寄存器或连续六字节的三轴数据
{
    uint8_t tx[BMI088_XYZ_BYTES + 2U] = {address | 0x80U};  // 地址最高位为 1 表示读寄存器
    uint8_t rx[BMI088_XYZ_BYTES + 2U];
    const uint16_t data_offset = port == GPIOA ? 2U : 1U;  // 跳过地址，加速度计还需跳过一个空字节
    if (!bmi088_transfer(port, pin, tx, rx, size + data_offset)) return false;
    memcpy(data, &rx[data_offset], size);
    return true;
}

static bool bmi088_write_and_verify(GPIO_TypeDef *port, uint16_t pin, uint8_t address, uint8_t value)  // 项目函数，写入并读回 BMI088 寄存器
{
    uint8_t tx[2] = {address, value};
    uint8_t rx[2];
    if (!bmi088_transfer(port, pin, tx, rx, sizeof(tx))) return false;
    HAL_Delay(2U);  // HAL 库，等待寄存器写入，再读回确认
    const uint8_t mask = (port == GPIOB && address == 0x10U) ? 0x7FU : 0xFFU;  // GYRO_BANDWIDTH 的 bit7 恒为 1
    return bmi088_read_registers(port, pin, address, rx, 1U) && (rx[0] & mask) == value;
}

void gimbal_attitude_start(void)  // 项目函数，探测两路芯片 ID 并设置量程和采样率
{
    uint8_t chip_id;
    HAL_Delay(20U);  // HAL 库，等待板载传感器上电
    // 加速度计在第一次片选上升沿进入 SPI，下一次读取才能取得 ID。
    if (!bmi088_read_registers(BMI088_ACCEL_CS, 0x00U, &chip_id, 1U) ||
        !bmi088_read_registers(BMI088_ACCEL_CS, 0x00U, &chip_id, 1U)) return;
    imu_status.accel_id = chip_id;
    if (!bmi088_read_registers(BMI088_GYRO_CS, 0x00U, &chip_id, 1U)) return;
    imu_status.gyro_id = chip_id;
    if (imu_status.accel_id != 0x1EU || imu_status.gyro_id != 0x0FU) return;

    imu_status.configured =
        bmi088_write_and_verify(BMI088_ACCEL_CS, 0x7CU, 0x00U) &&  // 加速度计退出休眠
        bmi088_write_and_verify(BMI088_ACCEL_CS, 0x7DU, 0x04U) &&  // 开启加速度采样
        bmi088_write_and_verify(BMI088_ACCEL_CS, 0x41U, 0x00U) &&  // 加速度计量程 ±3 g
        bmi088_write_and_verify(BMI088_ACCEL_CS, 0x40U, 0xA9U) &&  // 200 Hz 和普通滤波
        bmi088_write_and_verify(BMI088_GYRO_CS, 0x11U, 0x00U) &&   // 陀螺仪进入正常模式
        bmi088_write_and_verify(BMI088_GYRO_CS, 0x0FU, 0x00U) &&   // 陀螺仪量程 ±2000 °/s
        bmi088_write_and_verify(BMI088_GYRO_CS, 0x10U, 0x04U);     // 200 Hz 和 23 Hz 带宽
}

static int16_t read_le_i16(const uint8_t *bytes)  // 项目函数，把低字节在前的读数组合成有符号数
{
    return (int16_t)(((uint16_t)bytes[1] << 8) | bytes[0]);
}

static bool read_motion_sample(ImuSample *sample)  // 项目函数，两路 SPI 均读取成功后填入同一次采样
{
    uint8_t accel_rx[BMI088_XYZ_BYTES];
    uint8_t gyro_rx[BMI088_XYZ_BYTES];
    // 项目函数，分别从 0x12 和 0x02 起连续读取两个传感器的三轴数据。
    if (!bmi088_read_registers(BMI088_ACCEL_CS, 0x12U, accel_rx, sizeof(accel_rx)) ||
        !bmi088_read_registers(BMI088_GYRO_CS, 0x02U, gyro_rx, sizeof(gyro_rx))) return false;

    for (unsigned axis = 0; axis < 3U; ++axis)
    {
        sample->accel_g[axis] = read_le_i16(&accel_rx[2U * axis]) / BMI088_ACCEL_1G_COUNTS;
        sample->gyro_dps[axis] = read_le_i16(&gyro_rx[2U * axis]) * BMI088_GYRO_DPS_PER_COUNT;
    }
    return true;
}

static float length_squared(const float axes[3])  // 向量长度的平方，用于判定静止和归一化
{
    return axes[0] * axes[0] + axes[1] * axes[1] + axes[2] * axes[2];
}

static bool imu_calibrate_gyro(const float gyro[3], bool near_gravity, uint32_t elapsed_ms)  // 项目函数，累计静止样本估计陀螺仪零偏
{
    if (gyro_calibration.samples >= IMU_CALIBRATION_SAMPLES) return true;
    if (!near_gravity || elapsed_ms > GIMBAL_IMU_TIMEOUT_MS || length_squared(gyro) > 3.0f * 3.0f)
    {
        gyro_calibration = (GyroCalibration){0};  // 移动或采样超时，清除计数和三轴零偏
        return false;
    }
    ++gyro_calibration.samples;
    // 随样本更新三轴零偏均值，校准完成后从角速度读数中扣除。
    for (unsigned axis = 0; axis < 3U; ++axis)
        gyro_calibration.bias_dps[axis] += (gyro[axis] - gyro_calibration.bias_dps[axis]) / (float)gyro_calibration.samples;
    return gyro_calibration.samples == IMU_CALIBRATION_SAMPLES;
}

static bool accel_matches_prediction(float accel_sq)
{
    // 合加速度即使接近 1 g，持续的水平加速度也可能使它偏离重力方向。
    const float *a = imu_sample.accel_g;
    const float dot = a[0] * up_vector[0] + a[1] * up_vector[1] + a[2] * up_vector[2];
    const float min_cos = cosf(SPIN_ACCEL_MAX_ERROR_DEG / DEG_PER_RAD);
    return dot >= min_cos * sqrtf(accel_sq * length_squared(up_vector));
}

bool gimbal_attitude_update(uint32_t sample_ms, uint32_t elapsed_ms, bool chassis_spinning)
{
    const bool was_ready = gimbal_attitude.valid;
    gimbal_attitude.valid = false;  // 本轮成功解算后再将姿态标为有效
    gimbal_attitude.accel_rejected = false;
    if (!imu_status.configured) return false;

    if (!read_motion_sample(&imu_sample)) return false;
    const float accel_sq = length_squared(imu_sample.accel_g);
    const bool near_gravity = accel_sq >= 0.85f * 0.85f && accel_sq <= 1.15f * 1.15f;  // 合加速度接近 1 g 时才用来修正重力方向
    // 项目函数，合角速度不超过 3 °/s 且合加速度接近 1 g 时累计校准样本。
    if (!imu_calibrate_gyro(imu_sample.gyro_dps, near_gravity, elapsed_ms)) return false;
    if (elapsed_ms > GIMBAL_IMU_TIMEOUT_MS) return false;
    float gyro[3];  // 姿态积分使用扣除零偏后的角速度
    for (unsigned axis = 0; axis < 3U; ++axis)
        gyro[axis] = imu_sample.gyro_dps[axis] - gyro_calibration.bias_dps[axis];

    // 自旋时短暂丢样仍沿用最近的重力方向，避免恢复首帧把运动加速度直接当成水平参考。
    const bool resume_spin = chassis_spinning && !was_ready &&
                             sample_ms - gimbal_attitude.sample_ms <= GIMBAL_IMU_TIMEOUT_MS &&
                             length_squared(up_vector) > 0.0f;
    if (!was_ready && !resume_spin)
    {
        if (!near_gravity) return false;  // 初次有效采样或恢复采样时，用静态加速度建立重力参考
        memcpy(up_vector, imu_sample.accel_g, sizeof(up_vector));
    }
    else
    {
        const uint32_t step_ms = resume_spin ? sample_ms - gimbal_attitude.sample_ms : elapsed_ms;
        const float dt = (float)step_ms * 0.001f;
        const float angle_step = dt / DEG_PER_RAD;  // 与角速度相乘得到本次转过的弧度
        // 把世界向上向量更新到旋转后的板载坐标系，变化方向为 −ω × up。
        const float x = up_vector[0], y = up_vector[1], z = up_vector[2];
        up_vector[0] += (y * gyro[2] - z * gyro[1]) * angle_step;
        up_vector[1] += (z * gyro[0] - x * gyro[2]) * angle_step;
        up_vector[2] += (x * gyro[1] - y * gyro[0]) * angle_step;
        gimbal_attitude.accel_rejected = chassis_spinning && near_gravity && !accel_matches_prediction(accel_sq);
        if (near_gravity && !gimbal_attitude.accel_rejected)
        {
            const float magnitude = sqrtf(accel_sq);
            const float correction_s = chassis_spinning ? SPIN_ACCEL_CORRECTION_S : IMU_ACCEL_CORRECTION_S;
            const float weight = dt / (correction_s + dt);
            for (unsigned axis = 0; axis < 3U; ++axis)
                up_vector[axis] += weight * (imu_sample.accel_g[axis] / magnitude - up_vector[axis]);
        }
    }
    // 将估计的向上方向归一化，供下一轮姿态更新使用。
    const float magnitude = sqrtf(length_squared(up_vector));
    for (unsigned axis = 0; axis < 3U; ++axis) up_vector[axis] /= magnitude;

    // 按安装方向将板载 (X, Y, Z) 换到云台坐标 (−Y, X, Z)。
    const float horizontal_sq = up_vector[0] * up_vector[0] + up_vector[2] * up_vector[2];
    if (!isfinite(horizontal_sq) || horizontal_sq < 0.01f) return false;
    const float horizontal_component = sqrtf(horizontal_sq);
    gimbal_attitude.pitch_deg = atan2f(up_vector[1], horizontal_component) * DEG_PER_RAD;  // 板载 Y 方向的重力分量换算为物理俯仰角
    gimbal_attitude.pitch_rate_dps = (gyro[0] * up_vector[2] - gyro[2] * up_vector[0]) / horizontal_component;  // 补偿侧倾

    // 机头沿板载 -Y。将机头在水平面上的方位变化换算为航向角速度。
    const float yaw_rate = (gyro[0] * up_vector[0] + gyro[2] * up_vector[2]) / horizontal_sq;
    if (was_ready)
    {
        // 每个新样本只积分一次，首次有效和失效恢复时跳过缺失区间。
        const float delta_deg = 0.5f * (gimbal_attitude.yaw_rate_dps + yaw_rate) * elapsed_ms * 0.001f;
        gimbal_attitude.yaw_deg = remainderf(gimbal_attitude.yaw_deg + delta_deg, 360.0f);
    }
    gimbal_attitude.yaw_rate_dps = yaw_rate;
    gimbal_attitude.sample_ms = sample_ms;
    gimbal_attitude.valid = true;
    return true;
}
