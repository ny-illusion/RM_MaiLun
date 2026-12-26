#pragma once

#include "dbus_snapshot.hpp"
#include <cstdint>

// 中断写入的最新一帧原始遥控通道值，未归一化，拨杆和摇杆的中位为 1024。
extern volatile dbus_snapshot_t dbus_remote_raw;

void dbus_unpack_rx(const std::uint8_t data[8]);

void dbus_unpack_copy(dbus_snapshot_t* out);
