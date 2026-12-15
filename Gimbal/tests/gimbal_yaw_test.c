// 在 Gimbal 目录运行 gcc -std=c11 -Wall -Wextra -Werror -ICore/Inc tests/gimbal_yaw_test.c -lm -o build/yaw_test.exe
#include <assert.h>
#include <stdint.h>
#include <stdio.h>

// 主机测试用模拟时钟和反馈替代 HAL，直接检查控制器的锁定角和过渡状态。
#define __MAIN_H
typedef struct UART_HandleTypeDef UART_HandleTypeDef;
static uint32_t now;
static uint32_t HAL_GetTick(void) { return now; }
#include "../Core/Src/gimbal_yaw_control.c"

volatile GimbalAttitude gimbal_attitude;
static YawFeedback feedback;
static RC_SBUS_Snapshot remote;

void gimbal_can_read_yaw(YawFeedback *sample) { *sample = feedback; }

bool gimbal_remote_is_enabled(const RC_SBUS_Snapshot *rc, uint32_t ms)
{
    return rc->valid && !rc->failsafe && ms - rc->last_frame_ms <= 100U && rc->channels[REMOTE_SD] > 1400U;
}

static void reset(uint16_t sc)
{
    yaw_state = (YawState){0};
    remote = (RC_SBUS_Snapshot){.valid = 1};
    remote.channels[REMOTE_SD] = 1695;
    remote.channels[REMOTE_SC] = sc;
    remote.channels[REMOTE_FORWARD] = remote.channels[REMOTE_STRAFE] = 1024;
}

static int16_t sample(uint16_t stick, float angle, float world, float chassis)
{
    now += 5U;
    remote.last_frame_ms = now;
    remote.channels[REMOTE_YAW] = stick;
    gimbal_attitude = (GimbalAttitude){.valid = true, .sample_ms = now,
                                       .yaw_deg = angle, .yaw_rate_dps = world * 6.0f};
    feedback = (YawFeedback){.motor_received = true, .gyro_received = true,
                             .gyro_ms = now, .motor_ms = now, .chassis_rpm = chassis,
                             .rpm = (int16_t)roundf(world - chassis)};
    return gimbal_yaw_control_update(&remote, 5U);
}

static void test_start(void)
{
    reset(353);
    now = UINT32_MAX - 12U;
    sample(1024, 30, 0, 0);
    remote.channels[REMOTE_SC] = 1024;
    assert(sample(1024, 30, 0, 0) == 0);
    gimbal_yaw_control_remote_queued(&remote, now);
    const uint32_t edge = now;
    const int16_t first = sample(1024, 30, 0, 0);
    if (yaw_spin.start_lead_rpm > 0.0f && yaw_spin.start_window_ms > 5U)
        assert(first < 0);
    assert(yaw_state.integral_voltage == 0.0f);
    gimbal_yaw_control_remote_queued(&remote, now);
    assert(yaw_state.start_ms == edge);
    sample(1024, 31, 0, 5);
    assert(yaw_state.start_lead_rpm == 0.0f && yaw_state.hold_yaw_deg == 30);
    sample(1024, 31, 0, 0);
    assert(yaw_state.start_lead_rpm == 0.0f);
    remote.channels[REMOTE_SC] = 1695;
    gimbal_yaw_control_remote_queued(&remote, now);
    for (uint32_t i = 0; i <= yaw_spin.start_window_ms; i += 5U)
        sample(1024, 30, 0, 0);
    assert(yaw_state.start_lead_rpm == 0.0f);
}

static void test_release(int sign, uint16_t sc)
{
    reset(sc);
    const uint16_t stick = 1024 - sign * 201;
    sample(stick, 0, sign * 15, 30);
    float last = 15.0f;
    for (int i = 0; i < 10; ++i)
    {
        const float speed = 15.0f - i;
        sample(1024, sign * i, sign * speed, 30);
        const float goal = sign * yaw_state.release.target_rpm;
        assert(!yaw_state.holding && goal >= 0.0f && goal <= speed && goal <= last);
        last = goal;
    }
    sample(1024, sign * 10, 0, 30);
    assert(yaw_state.holding && yaw_state.hold_yaw_deg == sign * 10);
    remote.channels[REMOTE_SC] = sc == 1695 ? 1024 : 1695;
    sample(1024, sign * 11, 0, 30);
    assert(yaw_state.hold_yaw_deg == sign * 10);

    sample(stick, 0, sign * 10, 30);
    sample(1024, 0, sign * 8, 30);
    sample(2048 - stick, 0, sign * 3, 30);
    assert(!yaw_state.holding && yaw_state.release.elapsed_ms == 0);
    sample(1024, 20, sign * 1, 30);
    assert(yaw_state.holding && yaw_state.hold_yaw_deg == 20);

    sample(stick, 0, sign * 15, 30);
    for (uint32_t t = 0; t < yaw_spin.release_ms + yaw_spin.settle_ms; t += 5U)
        sample(1024, sign * 5, sign * 4, 30);
    assert(yaw_state.holding && yaw_state.release.target_rpm == 0.0f);
}

static void test_reset(void)
{
    reset(1695);
    sample(1225, 0, -15, 30);
    gimbal_yaw_control_remote_queued(&remote, now);
    sample(1024, -1, -13, 30);
    feedback.gyro_ms = now - 21U;
    assert(gimbal_yaw_control_update(&remote, 5) == 0);
    assert(!yaw_state.ready && !yaw_state.holding && yaw_state.release.from_rpm == 0.0f);
    sample(1024, -3, 0, 30);
    gimbal_yaw_control_remote_queued(&remote, now);
    assert(yaw_state.start_lead_rpm == 0.0f && yaw_state.hold_yaw_deg == -3);
    remote.channels[REMOTE_SD] = 353;
    assert(sample(1024, 0, 0, 30) == 0 && !yaw_state.holding && yaw_state.integral_voltage == 0.0f);
    reset(353);
    sample(1225, 0, -15, 0);
    sample(1024, 359, -13, 0);
    assert(yaw_state.holding && yaw_state.hold_yaw_deg == 359);
    const int16_t wrapped = sample(1024, 1, 0, 0);
    assert(wrapped < 0 && wrapped > -500);
}

int main(void)
{
    test_start();
    for (int sign = -1; sign <= 1; sign += 2)
    {
        test_release(sign, 1024);
        test_release(sign, 1695);
    }
    test_reset();
    puts("PASS: yaw spin lead, release, stick override, heading hold, wrap, feedback and SD");
    return 0;
}
