#ifndef DBUS_UNPACK_H
#define DBUS_UNPACK_H

#include "dbus_snapshot.h"

#ifdef __cplusplus
extern "C" {
#endif

void dbus_unpack_rx(const uint8_t data[8]);

void dbus_unpack_copy(dbus_snapshot_t *out);


#ifdef __cplusplus
}
#endif

#endif
