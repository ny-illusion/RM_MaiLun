// 主机测试。使用真实 CAN 接收回调、控制循环和发送打包，只模拟 HAL 与任务时钟。
// g++ -std=c++17 -Wall -Wextra -Werror -pedantic -Itests/mocks/imu -Itests/mocks -ICore/Inc tests/test_chassis_task.cpp Core/Src/chassis_task.cpp Core/Src/dbus_unpack.cpp Core/Src/dbus_provider.cpp Core/Src/can_bus.cpp Core/Src/gimbal_feedback.cpp Core/Src/gyro_feedback.cpp Core/Src/gyro_can.cpp Core/Src/chassis_ctrl.cpp Core/Src/chassis_mix.cpp Core/Src/chassis_motor.cpp Core/Src/motor_can.cpp -o build/test_chassis_task.exe
#include "mocks/chassis_board.hpp"
#include "chassis_config.hpp"
#include "chassis_ctrl.hpp"
#include "chassis_motor.hpp"

static void remote(uint8_t flags = 1, uint16_t forward = 1695, uint16_t sc = 1024, uint16_t sd = 1695)
{
    const uint16_t channels[] = {1024, forward, 1024, sc, sd};
    uint64_t packed = 0;
    for (unsigned i = 0; i < 5; ++i) packed |= uint64_t(channels[i]) << (11*i);
    uint8_t data[8]{};
    for (unsigned i = 0; i < 7; ++i) data[i] = uint8_t(packed >> (8*i));
    data[7] = flags;
    receive(&hcan1, 0x301, data);
}

static void test_motion_parameters()
{
    robot_input_t input{};
    input.enable = 1;
    input.use_gimbal = 1;
    gimbal_feedback_t feedback{0.375f, 100, 1};
    chassis_command_t command{};

    // 停车跟随时，角差超出死区 0.125 rad，处于减速区的一半。
    follow_param.follow_kp = 4.0f;
    follow_param.follow_deadband_rad = 0.25f;
    follow_param.follow_taper_rad = 0.25f;
    chassis_ctrl_step(&input, &feedback, 100, &command);
    assert(command.wz_radps == 0.25f);
    follow_param.follow_taper_rad = 0.0f;
    chassis_ctrl_step(&input, &feedback, 100, &command);
    assert(command.wz_radps == 0.5f);
    follow_param.follow_max = 0.125f;
    chassis_ctrl_step(&input, &feedback, 100, &command);
    assert(command.wz_radps == 0.125f);
    follow_param.follow_max = -1.0f;
    chassis_ctrl_step(&input, &feedback, 100, &command);
    assert(command.mode == CHASSIS_NULL);

    input.spin_mode = SPIN_ON;
    input.move_x = 0.5f;
    feedback.yaw_rel_rad = 0.0f;
    speed_param.vx_mps_max = 3.0f;
    speed_param.wz_radps_max = 2.0f;
    follow_param.gimbal_timeout_ms = 5U;
    chassis_ctrl_step(&input, &feedback, 105, &command);
    assert(command.vx_mps == 1.5f && command.wz_radps == 2.0f);
    chassis_ctrl_step(&input, &feedback, 106, &command);
    assert(command.mode == CHASSIS_NULL);
}

int main()
{
    can_bus_start();
    for (int i = 0; i < 199; ++i)
    {
        gyro_feedback_update(0.5f);
        now_ms += 5;
    }
    remote(); yaw(); motors();
    run();
    expect(0, 0, 0, 0);
    assert(gyro_frames == 0);

    // 云台尚未就绪也应收到第一帧 0x303，5 个控制周期只上报一次。
    remote(3);
    gyro_feedback_update(0.5f);
    run(5);
    expect(0, 0, 0, 0);
    assert(gyro_frames == 1 && gyro_payload == 0);
    remote();
    gyro_feedback_update(180.5f);
    run(5); // HAL 毫秒计数在这里回绕。
    expect(4000, -4000, -4000, 4000);
    assert(gyro_frames == 2 && gyro_payload == 1500);
    remote(1, 1024, 1600);
    run();
    expect(-4000, -4000, -4000, -4000);
    remote(); yaw(5048); // 云台左转 90 度，前进摇杆映射为底盘左移。
    run();
    expect(-4000, -4000, 4000, 4000);

    remote(1, 1695, 1024, 1024); run(); expect(0, 0, 0, 0); // SD 关
    remote(0); run(); expect(0, 0, 0, 0); // 遥控丢失
    remote(1, 1695, 2000); run(); expect(0, 0, 0, 0); // SC 异常
    remote(1, 1695, 1024, 2000); run(); expect(0, 0, 0, 0); // SD 异常

    // 分别让陀螺仪、云台、单个电机、遥控帧过期，其他信号保持新鲜。
    remote(); gyro_feedback_update(0.5f);
    now_ms += 20;
    yaw(); motors(); run(); expect(4000, -4000, -4000, 4000);
    run(); expect(0, 0, 0, 0);
    now_ms += 19;
    gyro_feedback_update(0.5f); motors(); run(); expect(0, 0, 0, 0);
    now_ms += 20;
    gyro_feedback_update(0.5f); yaw(); motors(3); run(); expect(0, 0, 0, 0);
    now_ms += 40;
    gyro_feedback_update(0.5f); yaw(); motors(); run(); expect(0, 0, 0, 0);

    remote();
    delay_extra = 2; // 模拟任务错过两个 tick，不能连续补发旧电流。
    run(2); expect(0, 0, 0, 0);
    run(); expect(4000, -4000, -4000, 4000);

    // 保持同一个任务运行，在两次控制之间改限速，检查实际 0x200 电流帧。
    motor_param.KI = 0.0f;
    between_cycles = [] {
        expect(4000, -4000, -4000, 4000);
        speed_param.motor_rpm_max = 200.0f;
    };
    run(2);
    between_cycles = nullptr;
    expect(500, -1500, -1500, 500);
    test_motion_parameters();
    std::printf("PASS: 1 ms chassis, %u motor frames, %u gyro frames\n", motor_frames, gyro_frames);
}
