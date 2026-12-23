// g++ -std=c++17 -Wall -Wextra -Werror -pedantic -Itests/mocks/imu -Itests/mocks -ICore/Inc tests/test_imu.cpp Core/Src/app_entry.cpp Core/Src/imu_bmi088.cpp Core/Src/gyro_feedback.cpp Core/Src/gyro_can.cpp -o build/test_imu.exe
#include "app_entry.h"
#include "can_bus.hpp"
#include "gyro_can.hpp"
#include "imu_bmi088.hpp"
#include "spi.h"
#include "task.h"
#include <cassert>
#include <cmath>
#include <cstdio>

SPI_HandleTypeDef hspi1;
CAN_HandleTypeDef hcan1{CAN1};
bool bus_off;
static uint32_t now_ms, mask, transfers, aborts, submissions;
static bool accel_high, gyro_high, pending, reject;
static int id = 0x0F, range, fail_request = -1;
static uint16_t raw, payload;

uint32_t HAL_GetTick() { return now_ms; }
uint32_t __get_PRIMASK() { return mask; }
void __disable_irq() { mask = 1; }
void __set_PRIMASK(uint32_t saved) { mask = saved; }
void HAL_GPIO_WritePin(int port, int pin, int state)
{
    if (port == GPIOA)
    {
        assert(pin == GPIO_PIN_4 && state == GPIO_PIN_SET);
        accel_high = true;
    }
    else
    {
        assert(port == GPIOB && pin == GPIO_PIN_0);
        gyro_high = state == GPIO_PIN_SET;
    }
}
void HAL_Delay(uint32_t ms)
{
    assert(ms == 100 && accel_high && gyro_high);
    now_ms += ms;
}
HAL_StatusTypeDef HAL_SPI_TransmitReceive(SPI_HandleTypeDef* spi, const uint8_t* tx,
                                          uint8_t* rx, uint16_t size, uint32_t timeout)
{
    assert(spi == &hspi1 && accel_high && !gyro_high && !mask);
    ++transfers;
    assert(tx[1] == 0);
    if (tx[0] == fail_request) return HAL_ERROR;
    rx[0] = 0xAA;
    if (tx[0] == 0x86)
    {
        assert(size == 3 && tx[2] == 0 && timeout == 2);
        rx[1] = static_cast<uint8_t>(raw);
        rx[2] = static_cast<uint8_t>(raw >> 8);
    }
    else
    {
        assert(size == 2 && timeout == 10 && (tx[0] == 0x80 || tx[0] == 0x8F));
        rx[1] = tx[0] == 0x80 ? id : range;
    }
    return HAL_OK;
}

void can_bus_start() { assert(accel_high && gyro_high); }
TickType_t xTaskGetTickCount() { return now_ms; }
static unsigned cycles, retry_waits;
struct EndTask {};
void vTaskDelayUntil(TickType_t* last_wake, TickType_t period)
{
    assert(*last_wake == now_ms && gyro_high);
    *last_wake += period;
    now_ms = *last_wake;
    if (period == IMU_RETRY_MS)
    {
        assert(!imu_debug.ready && imu_debug.read_status == -1);
        ++retry_waits;
        assert(retry_waits <= 3);
        // 第一次重试仍读不到 ID，第二次量程不符，第三次恢复。
        if (retry_waits == 2) { id = 0x0F; range = 1; }
        if (retry_waits == 3) { range = 0; }
        return;
    }
    assert(period == 5);
    if (--cycles == 0) throw EndTask{}; // 只在主机测试中退出任务循环。
}
static gyro_feedback_t run(unsigned count)
{
    cycles = count;
    const uint32_t before = transfers;
    try { app_imu_task(nullptr); } catch (EndTask&) {}
    assert(transfers - before == count && !mask);
    gyro_feedback_t result{};
    mask = 1;
    gyro_feedback_get(&result);
    assert(mask == 1);
    mask = 0;
    return result;
}

uint32_t HAL_CAN_IsTxMessagePending(const CAN_HandleTypeDef* can, uint32_t mailbox)
{
    assert(can == &hcan1 && mailbox == 2);
    return pending;
}
HAL_StatusTypeDef HAL_CAN_AbortTxRequest(CAN_HandleTypeDef* can, uint32_t mailbox)
{
    assert(can == &hcan1 && mailbox == 2);
    ++aborts;
    return HAL_OK;
}
HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef* can, const CAN_TxHeaderTypeDef* h,
                                      const uint8_t* data, uint32_t* mailbox)
{
    assert(can == &hcan1 && h->StdId == 0x303 && h->DLC == 2 &&
           h->IDE == CAN_ID_STD && h->RTR == CAN_RTR_DATA);
    if (reject) return HAL_ERROR;
    ++submissions;
    *mailbox = 2;
    payload = (data[0] << 8) | data[1];
    for (int i = 2; i < 8; ++i) assert(data[i] == 0);
    return HAL_OK;
}

static void test_sensor()
{
    float dps{};
    assert(!imu_read_gyro_z(dps) && transfers == 0);
    fail_request = 0x80;
    assert(!imu_check() && gyro_high && imu_debug.id_status == HAL_ERROR);
    fail_request = -1;
    id = 0xFF;
    assert(!imu_check() && imu_debug.range_status == -1 && transfers == 2);
    id = 0x0F;
    fail_request = 0x8F;
    assert(!imu_check() && gyro_high && imu_debug.range_status == HAL_ERROR);
    fail_request = -1;
    range = 1;
    assert(!imu_check() && !imu_read_gyro_z(dps) && transfers == 6);
    range = 0;
    app_init();
    assert(imu_debug.id == 0x0F && imu_debug.range == 0);
    raw = 0x8000;
    assert(imu_read_gyro_z(dps) && dps == -2000.0f && gyro_high);
    raw = 0x1234;
    assert(imu_read_gyro_z(dps) && imu_debug.z_raw == 0x1234);
    raw = 0xFFFF;
    assert(imu_read_gyro_z(dps) && imu_debug.z_raw == -1);
}

static void test_cold_start()
{
    const uint32_t before = imu_debug.probe_attempts;
    id = 0xFF;
    app_init();
    assert(!imu_debug.ready && gyro_high);
    const uint32_t start = now_ms;
    cycles = 1;
    raw = 0;
    try { app_imu_task(nullptr); } catch (EndTask&) {}
    assert(retry_waits == 3 && imu_debug.probe_attempts == before + 4);
    assert(now_ms - start == 3 * IMU_RETRY_MS + IMU_SAMPLE_MS);
    assert(imu_debug.ready && imu_debug.read_status == HAL_OK && gyro_high);
    gyro_feedback_t sample{};
    gyro_feedback_get(&sample);
    assert(!sample.valid && !gyro_can_send(sample)); // 校零期间禁止发布
}

static void test_feedback()
{
    raw = 16;
    assert(!run(100).valid);
    raw = 0xF000; // 校零时底盘转动，应重新计数。
    assert(!run(1).valid);
    raw = 32;
    gyro_feedback_update(NAN);
    fail_request = 0x86;
    assert(!run(1).valid && imu_debug.read_status == HAL_ERROR);
    fail_request = -1;
    assert(!run(199).valid);
    gyro_feedback_t sample = run(1);
    assert(sample.valid && sample.wz_gyro_radps == 0 && sample.last_update_ms == now_ms - 5);
    raw = 32 + 8192;
    sample = run(1);
    assert(std::fabs(sample.wz_gyro_radps - 8.726646f) < 0.00001f);
    fail_request = 0x86;
    gyro_feedback_t stale = run(5);
    assert(stale.last_update_ms == sample.last_update_ms && now_ms - stale.last_update_ms > 20);
    assert(!gyro_can_send(stale));
    fail_request = -1;
    raw = 32 + 65536 - 8192;
    sample = run(1);
    assert(std::fabs(sample.wz_gyro_radps + 8.726646f) < 0.00001f);
}

static void test_can()
{
    now_ms = 0;
    assert(!gyro_can_send({}) && !gyro_can_send({NAN, 0, 1}));
    const float pi = 3.14159265f;
    assert(gyro_can_send({pi, 0, 1}) && payload == 0x05DC); // 30 rpm
    pending = true;
    assert(!gyro_can_send({pi, 0, 1}) && aborts == 0);
    now_ms = 5;
    assert(!gyro_can_send({-pi, 5, 1}) && aborts == 1);
    pending = false;
    assert(!gyro_can_send({pi, 0, 1}) && submissions == 1);
    assert(gyro_can_send({-pi, 5, 1}) && payload == 0xFA24);
    now_ms = 10;
    bus_off = true;
    assert(!gyro_can_send({100, 10, 1}));
    bus_off = false;
    reject = true;
    assert(!gyro_can_send({100, 10, 1}));
    reject = false;
    assert(gyro_can_send({100, 10, 1}) && payload == 0x7FFF);
    now_ms = 15;
    assert(gyro_can_send({-100, 15, 1}) && payload == 0x8000);
    now_ms = 2;
    assert(gyro_can_send({pi / 3, UINT32_MAX - 1, 1}) && payload == 500);
    now_ms = 7;
    assert(gyro_can_send({0.0012f, 7, 1}) && payload == 1);
}

int main()
{
    test_sensor();
    test_cold_start();
    test_feedback();
    test_can();
    std::puts("PASS: BMI088 probe, SPI, 5 ms task, bias, rad/s, CAN1 0x303");
}
