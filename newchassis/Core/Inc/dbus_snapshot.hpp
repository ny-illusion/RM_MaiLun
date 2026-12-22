#pragma once

#include <cstdint>

#define SBUS_CHANNEL_COUNT 16
#define SBUS_CAN_ID 0x301U

//0x301快照

typedef struct
{
    std::uint16_t ch_sbus[SBUS_CHANNEL_COUNT];
    std::uint32_t last_ms;
    std::uint32_t frame_count;
    std::uint8_t valid;
    std::uint8_t sbus_lost;
    std::uint8_t yaw_ready;
} dbus_snapshot_t;
