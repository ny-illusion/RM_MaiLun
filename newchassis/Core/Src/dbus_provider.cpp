#include "dbus_provider.hpp"

#define STICK_CENTER          1024U
#define STICK_HALF_RANGE       671U
#define SD_ON                 1400U
#define SC_ON                 1358U
#define SWITCH_MIN             300U
#define SWITCH_MAX            1748U
#define LOST_MS                100U
#define STICK_DEADBAND        0.05f
#define GIMBAL_INSTALLED         1U

//遥感————归一
static float normalize_stick(std::uint16_t raw)
{
    float v = (static_cast<float>(STICK_CENTER) - static_cast<float>(raw)) /
              static_cast<float>(STICK_HALF_RANGE);

    if (v > 1.0f)  { v = 1.0f; }
    if (v < -1.0f) { v = -1.0f; }
    if (v < STICK_DEADBAND && v > -STICK_DEADBAND) { v = 0.0f; }

    return v;
}

//判断是否失效
std::uint8_t dbus_provider_read(robot_input_t* out, const dbus_snapshot_t& snap,
                                std::uint32_t now_ms)
{
    std::uint8_t sc_valid;
    std::uint8_t lost;

    if (out == nullptr) { return 0U; }

    out->move_x = 0.0f;
    out->move_y = 0.0f;
    out->move_z = 0.0f;
    out->spin_mode = SPIN_OFF;
    out->enable = 0U;
    out->use_gimbal = 0U;
    out->mouse_dx = 0.0f;
    out->mouse_dy = 0.0f;
    out->mouse_buttons = 0U;
    out->key_bits = 0U;
    out->mode = INPUT_NONE;
    out->mode_valid = 0U;

    sc_valid = static_cast<std::uint8_t>(
        (snap.ch_sbus[4] >= SWITCH_MIN) && (snap.ch_sbus[4] <= SWITCH_MAX));

    lost = static_cast<std::uint8_t>(
        (snap.valid == 0U) || (snap.sbus_lost != 0U) || ((now_ms - snap.last_ms) > LOST_MS));

    //失联的话 下游拿0力
    if (lost != 0U)
    {
        return 0U;
    }

    out->move_x = -normalize_stick(snap.ch_sbus[2]);
    out->move_y =  normalize_stick(snap.ch_sbus[3]);
    out->move_z =  normalize_stick(snap.ch_sbus[0]);
    out->spin_mode = (snap.ch_sbus[4] > SC_ON) ? SPIN_ON : SPIN_OFF;
    // 开关数据异常时禁用输出，防止误入无云台模式或误使能。
    out->enable = static_cast<std::uint8_t>(sc_valid && snap.ch_sbus[5] > SD_ON &&
                                            snap.ch_sbus[5] <= SWITCH_MAX);
    out->use_gimbal = static_cast<std::uint8_t>(GIMBAL_INSTALLED && sc_valid);
    out->mode = INPUT_DBUS;
    out->mode_valid = 1U;

    return 1U;
}
