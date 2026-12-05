#ifndef GAMEPAD_CONTROL_H
#define GAMEPAD_CONTROL_H

#include <stdbool.h>
#include <stdint.h>

// Turns a gamepad on J11 into the messages teleop.py would send for the
// current mode (drive, failsafe, trim, clutch, mode) and hands them straight
// to vehicle_accept_packet().
void gamepad_control_init(void);
// Call every control loop, before vehicle_update().
void gamepad_control_update(uint32_t now_us);
// Whether a pad was connected and reporting at the last update.
bool gamepad_control_connected(void);
// Call while J11 isn't a host: clears arming so the next pad starts disarmed.
void gamepad_control_disconnected(void);

#endif
