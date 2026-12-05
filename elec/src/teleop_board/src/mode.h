#ifndef MODE_H
#define MODE_H

#include <stdbool.h>
#include <stdint.h>

// One firmware, three modes (README.md). The mode is fixed from boot to the next reset:
// switching reboots into the new one, so each starts as cleanly as the separate builds
// it replaces did. Every power-up, crash or watchdog reset starts in MODE_VEHICLE.
#define MODE_VEHICLE   0u  // every safety check on; the only mode to drive in
#define MODE_BENCH     1u  // throttle interlocks off, steering and brake open loop
#define MODE_CALIBRATE 2u  // for pi/calibrate.py: no throttle, brake held, steering jog
#define MODE_COUNT     3u

// Who asked for the mode. A gamepad plugged into the board may only arm in bench mode if
// it asked for it itself (src/gamepad_control.c).
#define MODE_SOURCE_HOST 0u
#define MODE_SOURCE_PAD  1u

// Set by mode_init(), before anything else runs; read-only afterwards.
extern uint8_t teleop_mode;
extern uint8_t teleop_mode_source;

// Call first in main(). Takes the mode mode_reboot_into() left, once, then clears it.
void mode_init(void);
bool mode_valid(uint8_t mode);
// Reboots now (outputs back to their power-up state) into mode. Never returns.
void mode_reboot_into(uint8_t mode, uint8_t source);

#endif
