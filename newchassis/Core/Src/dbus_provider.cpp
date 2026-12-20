#include <stddef.h>
#include "dbus_provider.h"
#include "dbus_unpack.h"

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
static float normalize_stick(uint16_t raw)
{
    float v = ((float)STICK_CENTER - (float)raw) / (float)STICK_HALF_RANGE;

    if (v > 1.0f)  { v = 1.0f; }
    if (v < -1.0f) { v = -1.0f; }
    if (v < STICK_DEADBAND && v > -STICK_DEADBAND) { v = 0.0f; }
    
    return v;
}

//判断是否失效
uint8_t dbus_provider_read(robot_input_t *out, uint32_t now_ms)
{
    dbus_snapshot_t snap;
    uint8_t sc_valid;
    uint8_t lost;

    if(out == NULL) { return 0U; }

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

    dbus_unpack_copy(&snap);

    sc_valid = (uint8_t)((snap.ch_sbus[4] >= SWITCH_MIN) && (snap.ch_sbus[4] <= SWITCH_MAX));

    lost = (uint8_t)((snap.valid == 0U) || (snap.sbus_lost != 0U) || ((now_ms - snap.last_ms) > LOST_MS));

    //失联的话 下游拿0力
    if (lost != 0U)
    {
        return 0U;
    }
    
    out->move_x = -normalize_stick(snap.ch_sbus[2]); 
    out->move_y =  normalize_stick(snap.ch_sbus[3]);
    out->move_z =  normalize_stick(snap.ch_sbus[0]);
    out->spin_mode = (snap.ch_sbus[4] > SC_ON) ? SPIN_ON : SPIN_OFF;
    out->enable = (uint8_t)(snap.ch_sbus[5] > SD_ON);                              
    out->use_gimbal = (uint8_t)(GIMBAL_INSTALLED && sc_valid);
    out->mode = INPUT_DBUS;
    out->mode_valid = 1U;

    return 1U;
}
