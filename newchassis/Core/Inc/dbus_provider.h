#ifndef DBUS_PROVIDER_H
#define DBUS_PROVIDER_H

#include <stdint.h>
#include "robot_input.h"

#ifdef __cplusplus
extern "C" {
#endif

uint8_t dbus_provider_read(robot_input_t *out,uint32_t now_ms);

#ifdef __cplusplus
}
#endif

#endif
