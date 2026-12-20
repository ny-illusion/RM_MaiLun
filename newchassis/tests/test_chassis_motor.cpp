// 在项目根目录用主机编译器运行，模拟 CAN 收发，无需连接硬件。
// g++ -std=c++17 -Wall -Wextra -Werror -Itests/mocks -ICore/Inc tests/test_chassis_motor.cpp Core/Src/chassis_motor.cpp Core/Src/motor_can.cpp Core/Src/can_bus.cpp -o build/test_chassis_motor.exe
// ./build/test_chassis_motor.exe
#include "can.h"
#include "chassis_motor.hpp"
#include "dbus_unpack.h"
#include "gimbal_feedback.h"
#include "motor_can.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>

using namespace chassis;
using Frame = std::array<uint8_t, 8>;

static int checks;
#define CHECK(...) do { ++checks; if (!(__VA_ARGS__)) { \
    std::printf("FAIL line %d: %s\n", __LINE__, #__VA_ARGS__); std::exit(1); \
} } while (false)

static void test_speed_loop()
{
    MotorSpeedLoop loop;
    MotorFeedback feedback{};
    const MotorTargets move{{100, -100, 200, -200}, true};
    const MotorCurrents first{502, -502, 1004, -1004};
    CHECK(loop.step(move, feedback, 0) == MotorCurrents{});
    feedback.fill({100, 0, true});
    CHECK(loop.step(move, feedback, 100) == first);
    CHECK(loop.step(move, feedback, 101) == MotorCurrents{504, -504, 1008, -1008});
    CHECK(loop.step({}, feedback, 102) == MotorCurrents{});
    CHECK(loop.step(move, feedback, 103) == first);

    // 全零目标清积分并保留比例制动，单轮零目标仍然正常积分。
    feedback[0].rpm = 100;
    CHECK(loop.step({{}, true}, feedback, 104) == MotorCurrents{-500, 0, 0, 0});
    CHECK(loop.step({{0, -100, 0, 100}, true}, feedback, 105)[0] == -502);
    CHECK(loop.step({}, feedback, 106) == MotorCurrents{});
    feedback[0].rpm = 0;
    CHECK(loop.step({{800, -800, 900, -900}, true}, feedback, 107) ==
          MotorCurrents{4000, -4000, 4000, -4000});
    CHECK(loop.step(move, feedback, 108) == first);

    // 放大测试步长使积分触顶，再反向退出饱和。先钳位积分，再限流。
    loop.reset();
    CHECK(loop.step(move, feedback, 109, 5.0f) == MotorCurrents{4000, -4000, 4000, -4000});
    CHECK(loop.step({{-1000, 1000, -1000, 1000}, true}, feedback, 110) ==
          MotorCurrents{2980, -2980, 2980, -2980});
    for (float dt : {0.0f, -0.001f, NAN, INFINITY})
    {
        CHECK(loop.step(move, feedback, 111, dt) == MotorCurrents{});
        CHECK(loop.step(move, feedback, 112) == first);
    }
    for (float bad : {NAN, INFINITY, -INFINITY})
    {
        auto invalid = move;
        invalid.rpm[3] = bad;
        CHECK(loop.step(invalid, feedback, 113) == MotorCurrents{});
        CHECK(loop.step(move, feedback, 114) == first);
    }
    feedback[3].valid = false;
    CHECK(loop.step(move, feedback, 115) == MotorCurrents{});
    feedback.fill({0xfffffff0U, 0, true});
    CHECK(loop.step(move, feedback, 4) == first); // 跨越 tick 回绕，恰好 20 ms。
    feedback[0].last_update_ms = 5;
    CHECK(loop.step(move, feedback, 5) == MotorCurrents{});
    feedback.fill({5, 0, true});
    CHECK(loop.step(move, feedback, 5) == first);
}

// 以下桩函数通过实际 CAN 中断回调提供反馈，并捕获发给电调的整帧。
CAN_HandleTypeDef hcan1{CAN1}, hcan2{CAN2};
static uint32_t now_ms, mask, submissions, aborts;
static bool rx_ready, pending, reject, reject_abort;
bool bus_off;
static CAN_RxHeaderTypeDef rx;
static Frame incoming, sent;
uint32_t HAL_GetTick() { return now_ms; }
uint32_t __get_PRIMASK() { return mask; }
void __disable_irq() { mask = 1; }
void __set_PRIMASK(uint32_t saved) { mask = saved; }
void Error_Handler() { std::abort(); }
void dbus_unpack_rx(const uint8_t*) { std::abort(); }
void gimbal_feedback_set(float) { std::abort(); }
HAL_StatusTypeDef HAL_CAN_ConfigFilter(CAN_HandleTypeDef*, const CAN_FilterTypeDef*) { return HAL_OK; }
HAL_StatusTypeDef HAL_CAN_Start(CAN_HandleTypeDef*) { return HAL_OK; }
uint32_t HAL_CAN_GetRxFifoFillLevel(const CAN_HandleTypeDef*, uint32_t) { return rx_ready; }
HAL_StatusTypeDef HAL_CAN_GetRxMessage(CAN_HandleTypeDef*, uint32_t, CAN_RxHeaderTypeDef* h, uint8_t* d)
{
    *h = rx;
    std::copy(incoming.begin(), incoming.end(), d);
    rx_ready = false;
    return HAL_OK;
}
uint32_t HAL_CAN_IsTxMessagePending(const CAN_HandleTypeDef*, uint32_t) { return pending; }
HAL_StatusTypeDef HAL_CAN_AbortTxRequest(CAN_HandleTypeDef* h, uint32_t mailbox)
{
    CHECK(h == &hcan2 && mailbox == 2);
    ++aborts;
    return reject_abort ? HAL_ERROR : HAL_OK;
}
HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef* h, const CAN_TxHeaderTypeDef* header,
                                      const uint8_t* data, uint32_t* mailbox)
{
    CHECK(h == &hcan2 && header->StdId == 0x200 && header->IDE == CAN_ID_STD &&
          header->RTR == CAN_RTR_DATA && header->DLC == 8);
    ++submissions;
    if (reject) return HAL_ERROR;
    *mailbox = 2;
    std::copy_n(data, 8, sent.begin());
    return HAL_OK;
}

static void inject(uint32_t id, int16_t rpm, uint32_t dlc = 8, uint32_t ide = 0, uint32_t rtr = 0)
{
    rx = {id, ide, rtr, dlc};
    const auto bits = static_cast<uint16_t>(rpm);
    incoming = {1, 2, static_cast<uint8_t>(bits >> 8), static_cast<uint8_t>(bits), 3, 4, 5, 6};
    rx_ready = true;
    HAL_CAN_RxFifo0MsgPendingCallback(&hcan2);
}

static void test_motor_can()
{
    const MotorTargets move{{200, -200, 500, -500}, true};
    const Frame first{0x01, 0xf6, 0xfe, 0x0a, 0x03, 0xec, 0xfc, 0x14};
    inject(0x201, 100);
    inject(0x202, -100);
    inject(0x203, 300);
    inject(0x204, -300, 7);
    inject(0x204, -300, 8, 1);
    inject(0x204, -300, 8, 0, 1);
    inject(0x200, 42);
    inject(0x205, 42);
    CHECK(submissions == 0);
    CHECK(motor_can::update_1ms(move) && sent == Frame{});
    inject(0x204, -300);
    mask = 1;
    CHECK(motor_can::update_1ms(move) && sent == first && mask == 1);
    mask = 0;
    CHECK(motor_can::update_1ms({}) && sent == Frame{} && mask == 0);

    now_ms = 21;
    inject(0x201, 100);
    inject(0x202, -100);
    inject(0x203, 300);
    CHECK(motor_can::update_1ms(move) && sent == Frame{});
    inject(0x204, -300);
    CHECK(motor_can::update_1ms(move) && sent == first);

    // 邮箱阻塞期间不堆积指令，故障恢复先提交零帧。
    pending = true;
    reject_abort = true;
    const auto count = submissions;
    CHECK(!motor_can::update_1ms(move) && aborts == 1);
    reject_abort = false;
    CHECK(!motor_can::update_1ms({}) && aborts == 2);
    CHECK(!motor_can::update_1ms(move) && aborts == 2 && submissions == count);
    CHECK(motor_can::consecutive_tx_failures() == 3);
    pending = false;
    CHECK(motor_can::update_1ms(move) && sent == Frame{});
    CHECK(motor_can::consecutive_tx_failures() == 0);
    CHECK(motor_can::update_1ms(move) && sent == first);
    reject = true;
    CHECK(!motor_can::update_1ms(move) && motor_can::consecutive_tx_failures() == 1);
    reject = false;
    CHECK(motor_can::update_1ms(move) && sent == Frame{});
    pending = true;
    CHECK(!motor_can::update_1ms(move) && aborts == 2); // 不撤销待发的零帧
    pending = false;
    CHECK(motor_can::update_1ms(move) && sent == Frame{});
    CHECK(motor_can::update_1ms(move) && sent == first);
    bus_off = true;
    const auto before_offline = submissions;
    CHECK(!motor_can::update_1ms(move) && submissions == before_offline);
    bus_off = false;
    CHECK(motor_can::update_1ms(move) && sent == Frame{});
    CHECK(motor_can::update_1ms(move) && sent == first);
}

int main()
{
    test_speed_loop();
    test_motor_can();
    std::printf("PASS: motor PI and CAN2, %d checks\n", checks);
}
