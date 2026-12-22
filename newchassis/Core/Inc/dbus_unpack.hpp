#pragma once

#include "dbus_snapshot.hpp"
#include <cstdint>

void dbus_unpack_rx(const std::uint8_t data[8]);

void dbus_unpack_copy(dbus_snapshot_t* out);
