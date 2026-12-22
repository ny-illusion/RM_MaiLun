// 在项目根目录用主机编译器运行，模拟 CAN 收发，无需连接硬件。
// g++ -std=c++17 -Wall -Wextra -Werror -Itests/mocks -ICore/Inc tests/test_chassis_motor.cpp Core/Src/chassis_motor.cpp Core/Src/motor_can.cpp Core/Src/can_bus.cpp -o build/test_chassis_motor.exe
// ./build/test_chassis_motor.exe
#include "can.h"
#include "chassis_motor.hpp"
#include "dbus_unpack.hpp"
#include "gimbal_feedback.hpp"
#include "motor_can.hpp"
#include <algorithm>
#include <cmath>
#include <stdint.h>
#include <cstdio>
#include <cstdlib>

static int checks;
#define CHECK(...) do { ++checks; if (!(__VA_ARGS__)) { \
    std::printf("FAIL line %d: %s\n", __LINE__, #__VA_ARGS__); std::exit(1); \
} } while (false)

static void fill_feedback(MotorFeedback_t feedback[MOTOR_COUNT], uint32_t time_ms)
{
    for (int i = 0; i < MOTOR_COUNT; ++i)
    {
        feedback[i] = {time_ms, 0, true};
    }
}

static bool currents_match(const int16_t currents[MOTOR_COUNT],
                           int16_t fl, int16_t fr, int16_t rr, int16_t rl)
{
    return currents[0] == fl && currents[1] == fr && currents[2] == rr && currents[3] == rl;
}

static void test_speed_loop()
{
    MotorSpeedLoop loop;
    MotorFeedback_t feedback[MOTOR_COUNT]{};
    int16_t currents[MOTOR_COUNT] = {1, 2, 3, 4};
    const MotorTargets_t move{{100, -100, 200, -200}, true};

    // 重复使用同一个电流数组，反馈无效、失能或超时后不能残留上次的电流。
    loop.step(move, feedback, currents, 0);
    CHECK(currents_match(currents, 0, 0, 0, 0));
    fill_feedback(feedback, 100);
    loop.step(move, feedback, currents, 100);
    CHECK(currents_match(currents, 502, -502, 1004, -1004));
    loop.step(move, feedback, currents, 101);
    CHECK(currents_match(currents, 504, -504, 1008, -1008));
    loop.step({}, feedback, currents, 102);
    CHECK(currents_match(currents, 0, 0, 0, 0));
    loop.step(move, feedback, currents, 103);
    CHECK(currents_match(currents, 502, -502, 1004, -1004));

    // 全零目标清积分并保留比例制动，单轮零目标仍然正常积分。
    feedback[0].real_rpm = 100;
    loop.step({{}, true}, feedback, currents, 104);
    CHECK(currents_match(currents, -500, 0, 0, 0));
    loop.step({{0, -100, 0, 100}, true}, feedback, currents, 105);
    CHECK(currents[0] == -502);
    loop.step({}, feedback, currents, 106);
    CHECK(currents_match(currents, 0, 0, 0, 0));
    feedback[0].real_rpm = 0;
    loop.step({{800, -800, 900, -900}, true}, feedback, currents, 107);
    CHECK(currents_match(currents, 4000, -4000, 4000, -4000));
    loop.step(move, feedback, currents, 108);
    CHECK(currents_match(currents, 502, -502, 1004, -1004));

    // 放大测试步长使积分触顶，再反向退出饱和。先钳位积分，再限流。
    loop.reset();
    loop.step(move, feedback, currents, 109, 5.0f);
    CHECK(currents_match(currents, 4000, -4000, 4000, -4000));
    loop.step({{-1000, 1000, -1000, 1000}, true}, feedback, currents, 110);
    CHECK(currents_match(currents, 2980, -2980, 2980, -2980));
    for (float dt : {0.0f, -0.001f, NAN, INFINITY})
    {
        loop.step(move, feedback, currents, 111, dt);
        CHECK(currents_match(currents, 0, 0, 0, 0));
        loop.step(move, feedback, currents, 112);
        CHECK(currents_match(currents, 502, -502, 1004, -1004));
    }
    for (float bad : {NAN, INFINITY, -INFINITY})
    {
        MotorTargets_t invalid = move;
        invalid.rpm[3] = bad;
        loop.step(invalid, feedback, currents, 113);
        CHECK(currents_match(currents, 0, 0, 0, 0));
        loop.step(move, feedback, currents, 114);
        CHECK(currents_match(currents, 502, -502, 1004, -1004));
    }
    feedback[3].valid = false;
    loop.step(move, feedback, currents, 115);
    CHECK(currents_match(currents, 0, 0, 0, 0));

    // 跨越 tick 回绕，恰好 20 ms 时可用，21 ms 时超时。
    fill_feedback(feedback, 0xfffffff0U);
    loop.step(move, feedback, currents, 4);
    CHECK(currents_match(currents, 502, -502, 1004, -1004));
    feedback[0].last_ms = 5;
    loop.step(move, feedback, currents, 5);
    CHECK(currents_match(currents, 0, 0, 0, 0));
    fill_feedback(feedback, 5);
    loop.step(move, feedback, currents, 5);
    CHECK(currents_match(currents, 502, -502, 1004, -1004));
}

// 以下桩函数通过实际 CAN 中断回调提供反馈，并捕获发给电调的整帧。
CAN_HandleTypeDef hcan1{CAN1}, hcan2{CAN2};
static uint32_t now_ms, mask, submissions, aborts;
static bool rx_ready, pending, reject, reject_abort;
bool bus_off;
static CAN_RxHeaderTypeDef rx;
static uint8_t incoming[8] = {1, 2, 0, 0, 3, 4, 5, 6};
static uint8_t sent[8];

static bool sent_matches(const uint8_t expected[8])
{
    return std::equal(sent, sent + 8, expected);
}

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
    std::copy_n(incoming, 8, d);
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
    std::copy_n(data, 8, sent);
    return HAL_OK;
}

static void inject(uint32_t id, int16_t rpm, uint32_t dlc = 8,
                   uint32_t ide = 0, uint32_t rtr = 0)
{
    rx = {id, ide, rtr, dlc};
    const auto bits = static_cast<uint16_t>(rpm);
    incoming[2] = static_cast<uint8_t>(bits >> 8);
    incoming[3] = static_cast<uint8_t>(bits);
    rx_ready = true;
    HAL_CAN_RxFifo0MsgPendingCallback(&hcan2);
}

static void test_motor_can()
{
    const MotorTargets_t move{{200, -200, 500, -500}, true};
    const uint8_t zero[8]{};
    const uint8_t first[8] = {0x01, 0xf6, 0xfe, 0x0a, 0x03, 0xec, 0xfc, 0x14};
    inject(0x201, 100);
    inject(0x202, -100);
    inject(0x203, 300);
    inject(0x204, -300, 7);
    inject(0x204, -300, 8, 1);
    inject(0x204, -300, 8, 0, 1);
    inject(0x200, 42);
    inject(0x205, 42);
    CHECK(submissions == 0);
    CHECK(motor_can_update_1ms(move) && sent_matches(zero));
    inject(0x204, -300);
    mask = 1;
    CHECK(motor_can_update_1ms(move) && sent_matches(first) && mask == 1);
    mask = 0;
    CHECK(motor_can_update_1ms({}) && sent_matches(zero) && mask == 0);

    now_ms = 21;
    inject(0x201, 100);
    inject(0x202, -100);
    inject(0x203, 300);
    CHECK(motor_can_update_1ms(move) && sent_matches(zero));
    inject(0x204, -300);
    CHECK(motor_can_update_1ms(move) && sent_matches(first));

    // 邮箱阻塞期间不堆积指令，故障恢复先提交零帧。
    pending = true;
    reject_abort = true;
    const auto count = submissions;
    CHECK(!motor_can_update_1ms(move) && aborts == 1);
    reject_abort = false;
    CHECK(!motor_can_update_1ms({}) && aborts == 2);
    CHECK(!motor_can_update_1ms(move) && aborts == 2 && submissions == count);
    CHECK(motor_can_consecutive_tx_failures() == 3);
    pending = false;
    CHECK(motor_can_update_1ms(move) && sent_matches(zero));
    CHECK(motor_can_consecutive_tx_failures() == 0);
    CHECK(motor_can_update_1ms(move) && sent_matches(first));
    reject = true;
    CHECK(!motor_can_update_1ms(move) && motor_can_consecutive_tx_failures() == 1);
    reject = false;
    CHECK(motor_can_update_1ms(move) && sent_matches(zero));
    pending = true;
    CHECK(!motor_can_update_1ms(move) && aborts == 2); // 不撤销待发的零帧
    pending = false;
    CHECK(motor_can_update_1ms(move) && sent_matches(zero));
    CHECK(motor_can_update_1ms(move) && sent_matches(first));
    bus_off = true;
    const auto before_offline = submissions;
    CHECK(!motor_can_update_1ms(move) && submissions == before_offline);
    bus_off = false;
    CHECK(motor_can_update_1ms(move) && sent_matches(zero));
    CHECK(motor_can_update_1ms(move) && sent_matches(first));
}

static void test_live_parameters()
{
    MotorSpeedLoop loop;
    MotorFeedback_t feedback[MOTOR_COUNT]{};
    fill_feedback(feedback, 100);
    int16_t currents[MOTOR_COUNT]{};
    const MotorTargets_t move{{100, -100, 200, -200}, true};

    // 先让积分饱和，再调低积分限幅，不应保留之前的大积分。
    loop.step(move, feedback, currents, 100, 5.0f);
    motor_param.PidLimit = 10.0f;
    loop.step(move, feedback, currents, 101);
    CHECK(currents_match(currents, 510, -510, 1010, -1010));
    motor_param.KI = 0.0f;
    loop.step(move, feedback, currents, 102);
    CHECK(currents_match(currents, 500, -500, 1000, -1000));
    motor_param.KP = 2.0f;
    motor_param.CurrentLimit = 300.0f;
    loop.step(move, feedback, currents, 103);
    CHECK(currents_match(currents, 200, -200, 300, -300));
    motor_param.KI = 10.0f;
    loop.step(move, feedback, currents, 104);
    CHECK(currents_match(currents, 201, -201, 300, -300));

    // 无效限幅、增益或过期反馈应清积分并停发非零电流。
    motor_param.CurrentLimit = 32768.0f;
    loop.step(move, feedback, currents, 105);
    CHECK(currents_match(currents, 0, 0, 0, 0));
    motor_param.CurrentLimit = 300.0f;
    motor_param.KP = NAN;
    loop.step(move, feedback, currents, 106);
    CHECK(currents_match(currents, 0, 0, 0, 0));
    motor_param.KP = 2.0f;
    motor_param.FeedbackTimeout = 7U;
    loop.step(move, feedback, currents, 107);
    CHECK(currents_match(currents, 201, -201, 300, -300));
    loop.step(move, feedback, currents, 108);
    CHECK(currents_match(currents, 0, 0, 0, 0));
}

int main()
{
    test_speed_loop();
    test_motor_can();
    test_live_parameters();
    std::printf("PASS: motor PI and CAN2, %d checks\n", checks);
}
