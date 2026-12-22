// 由 tests/CMakeLists.txt 链接 ../Gimbal 原版 C 代码和 newchassis 的 C++ 代码。
#include "mocks/chassis_board.hpp"
#include "dbus_unpack.hpp"

extern "C" {
void peer_start();
void peer_input(uint32_t time_ms, const uint8_t* sbus);
void peer_receive(uint32_t id, const uint8_t* data, uint32_t length);
bool peer_step(uint8_t* data, bool attitude_ok);
float peer_rpm();
}

// 从旧云台 USART3 的单字节接收入口开始测试，0x301 由原云台代码打包。
static void send_sbus(unsigned t)
{
    const uint32_t time_ms = 700 + t; // 两块板的上电时间不同。
    if (t % 10 != 0 || (t >= 1310 && t < 1430))
    {
        peer_input(time_ms, nullptr);
        return;
    }
    const bool spin = t == 1010;
    const bool strafe = t == 1040;
    const bool middle = t == 1100;
    const uint16_t forward = (spin || strafe || middle) ? 1024 : (t < 1010 ? 1066 : 1695);
    const uint16_t sc = spin ? 1695 : (middle ? 1024 : 353);
    const uint16_t sd = t == 1020 ? 353 : 1695;
    const uint16_t turn = strafe ? 1300 : 1024;
    const uint16_t sideways = strafe ? 353 : 1024;
    const uint16_t channels[] = {turn, 1024, forward, sideways, sc, sd};
    uint8_t sbus[25] = {0x0F};
    for (unsigned i = 0; i < 6; ++i)
    {
        for (unsigned bit = 0; bit < 11; ++bit)
        {
            const unsigned pos = i * 11 + bit;
            sbus[1 + pos / 8] |= ((channels[i] >> bit) & 1U) << (pos % 8);
        }
    }
    if (t == 1030) sbus[23] = 0x08; // 接收机报告失控。
    peer_input(time_ms, sbus);
}

int main()
{
    peer_start();
    can_bus_start();
    now_ms = 3000;
    unsigned remote_frames = 0;
    for (unsigned t = 0; t < 1440; ++t)
    {
        send_sbus(t);
        if (t < 1110 || t >= 1150)
        {
            // 0x20A 来自 Yaw 电机，同一帧送到两块板。
            const uint8_t encoder[8] = {0x0B, 0xB8};
            yaw(3000);
            peer_receive(0x20A, encoder, 8);
        }
        motors();
        uint8_t data[8]{};
        const bool sent = peer_step(data, t < 1160 || t >= 1170);
        assert(sent == (t % 10 == 0));
        if (sent)
        {
            ++remote_frames;
            if (t < 1180 || t >= 1300) receive(&hcan1, 0x301, data);
            if (t == 990 || t == 1070 || t == 1130 || t == 1160) assert(data[7] == 3);
            if (t == 1000 || t == 1100 || t == 1150 || t == 1170) assert(data[7] == 1);
            if (t == 1030 || t == 1410) assert(data[7] == 0);
        }

        // 先静止校零，再模拟正转和反转。0x303 由实际的 1ms 控制任务发送。
        if (t % 5 == 0)
        {
            const float dps = t < 1000 ? 0.0f : (t < 1010 ? 180.0f : -180.0f);
            gyro_feedback_update(0.5f + dps);
        }
        const unsigned before = gyro_frames;
        run();
        assert(gyro_frames - before == unsigned(t >= 995 && t % 5 == 0));
        if (gyro_frames != before && (t < 1050 || t >= 1090))
        {
            peer_receive(0x303, gyro_data, 2);
            const float rpm = peer_rpm();
            assert(rpm == (t < 1000 ? 0.0f : (t < 1010 ? 30.0f : -30.0f)));
            if (t == 1000 || t == 1010)
                std::printf("t=%u ms: 0x303 %02X %02X -> Gimbal %g rpm\n",
                            t, gyro_data[0], gyro_data[1], rpm);
        }

        if (t < 1000 || (t >= 1020 && t < 1040) || (t >= 1070 && t < 1100) ||
            (t >= 1130 && t < 1150) || (t >= 1160 && t < 1170) ||
            (t >= 1271 && t < 1300) || (t >= 1410 && t < 1430))
        {
            expect(0, 0, 0, 0);
        }
        else if (t == 1000)
        {
            // 小摇杆输入，不触及电流限幅，验证转速换算与轮序。
            dbus_snapshot_t snap{};
            dbus_unpack_copy(&snap);
            assert(snap.yaw_ready && !snap.sbus_lost && snap.ch_sbus[2] == 1066);
            expect(2011, -3015, -3015, 2011);
        }
        else if (t >= 1010 && t < 1020) expect(-4000, -4000, -4000, -4000);
        else if (t >= 1040 && t < 1050)
        {
            dbus_snapshot_t snap{};
            dbus_unpack_copy(&snap);
            assert(snap.ch_sbus[0] == 1300 && snap.ch_sbus[3] == 353);
            expect(-4000, -4000, 4000, 4000);
        }
        else if (t >= 1100 && t < 1110)
        {
            // 新底盘 SC 中档跟随，摇杆回中、Yaw 正对时对 100 rpm 反馈做比例制动。
            expect(-500, -500, -500, -500);
        }
        else if (t >= 1040) expect(4000, -4000, -4000, 4000);
        else assert(currents[0] > 0 && currents[1] < 0 && currents[2] < 0 && currents[3] > 0);
    }
    std::printf("PASS: 0x301=%u, 0x303=%u, 0x200=%u, handshake, failsafe, loss and recovery\n",
                remote_frames, gyro_frames, motor_frames);
}
