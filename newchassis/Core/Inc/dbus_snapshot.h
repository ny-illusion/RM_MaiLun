#ifndef DBUS_SNAPSHOT_H
#define DBUS_SNAPSHOT_H

#include <stdint.h>

#define SBUS_CHANNEL_COUNT 16
#define SBUS_CAN_ID 0x301U

//0x301快照

typedef struct
{
    uint16_t ch_sbus[SBUS_CHANNEL_COUNT];
    uint32_t last_ms;
    uint32_t frame_count;
    uint8_t valid;
    uint8_t sbus_lost;
    uint8_t yaw_ready;
} dbus_snapshot_t;

#endif

