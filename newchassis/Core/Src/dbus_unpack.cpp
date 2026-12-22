#include "dbus_unpack.hpp"

#if defined(DBUS_UNPACK_HOST_TEST)
std::uint32_t HAL_GetTick(void);
#else
#include "main.h"
#endif

static volatile dbus_snapshot_t snap;

void dbus_unpack_rx(const std::uint8_t data[8])
{
    static const std::uint8_t ch_chassis[] = {0, 2, 3, 4, 5};
    std::uint64_t packed = 0U;
    unsigned i;

    for (i = 0U; i < 7U; i++)
    {
        packed |= static_cast<std::uint64_t>(data[i]) << (8U * i);
    }

    for (i = 0U; i < sizeof(ch_chassis); i++)
    {
        snap.ch_sbus[ch_chassis[i]] = static_cast<std::uint16_t>((packed >> (11U * i)) & 0x7FFU);
    }

    snap.valid = 1U;
    snap.sbus_lost = static_cast<std::uint8_t>((data[7] & 0x01U) == 0U);
    snap.yaw_ready = static_cast<std::uint8_t>((data[7] & 0x02U) == 0U);
    snap.last_ms = HAL_GetTick();
    snap.frame_count++;
}

void dbus_unpack_copy(dbus_snapshot_t* out)
{
#if !defined(DBUS_UNPACK_HOST_TEST)
    const std::uint32_t saved = __get_PRIMASK();
    __disable_irq();
#endif
    // Keep all volatile reads in one critical section for a consistent CAN frame.
    for (unsigned i = 0; i < SBUS_CHANNEL_COUNT; ++i)
    {
        out->ch_sbus[i] = snap.ch_sbus[i];
    }
    out->last_ms = snap.last_ms;
    out->frame_count = snap.frame_count;
    out->valid = snap.valid;
    out->sbus_lost = snap.sbus_lost;
    out->yaw_ready = snap.yaw_ready;
#if !defined(DBUS_UNPACK_HOST_TEST)
    __set_PRIMASK(saved);
#endif
}
