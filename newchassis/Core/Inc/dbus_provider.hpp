#pragma once

#include <cstdint>
#include "dbus_snapshot.hpp"
#include "robot_input.hpp"

// 使用控制任务已经复制的那一帧，摇杆和 yaw_ready 必须来自同一帧。
std::uint8_t dbus_provider_read(robot_input_t* out, const dbus_snapshot_t& snap,
                                std::uint32_t now_ms);
