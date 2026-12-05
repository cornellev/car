#ifndef GAMEPAD_CONTROL_H
#define GAMEPAD_CONTROL_H

#include <stdint.h>

// GAMEPAD_MODE: turns the USB gamepad into the same command, failsafe and
// clutch messages teleop.py sends the bench firmware, and hands them straight
// to vehicle_accept_packet().
void gamepad_control_init(void);
// Call every control loop, before vehicle_update().
void gamepad_control_update(uint32_t now_us);

#endif
