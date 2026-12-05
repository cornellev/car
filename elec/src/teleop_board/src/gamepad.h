#ifndef GAMEPAD_H
#define GAMEPAD_H

#include <stdbool.h>
#include <stdint.h>

// Buttons by position (Linux gamepad layout), as in the Pi's controls.py.
#define GAMEPAD_BTN_SOUTH      0x0001u  // Cross
#define GAMEPAD_BTN_EAST       0x0002u  // Circle
#define GAMEPAD_BTN_WEST       0x0004u  // Square
#define GAMEPAD_BTN_NORTH      0x0008u  // Triangle
#define GAMEPAD_BTN_SELECT     0x0010u  // Share / Create
#define GAMEPAD_BTN_START      0x0020u  // Options
#define GAMEPAD_BTN_DPAD_UP    0x0040u
#define GAMEPAD_BTN_DPAD_DOWN  0x0080u
#define GAMEPAD_BTN_DPAD_LEFT  0x0100u
#define GAMEPAD_BTN_DPAD_RIGHT 0x0200u

typedef struct {
    bool connected;
    float steer;        // left stick X: -1 full left .. +1 full right
    float throttle;     // right trigger: 0 released .. 1 fully pressed
    float brake;        // left trigger: 0 released .. 1 fully pressed
    float brake_stick;  // right stick Y: -1 pulled down .. +1 pushed up
    uint16_t buttons;   // GAMEPAD_BTN_*
} gamepad_state_t;

// USB host for one wired Sony DualShock 4 or DualSense on the RP2040's
// native USB port.
void gamepad_init(void);
// Call every loop: runs the USB host stack and sends pending outputs.
void gamepad_task(uint32_t now_us);
gamepad_state_t gamepad_state(uint32_t now_us);
// Rumble strength 0..1 (both motors) and lightbar color; sent on change.
void gamepad_set_rumble(float strength);
void gamepad_set_lightbar(uint8_t red, uint8_t green, uint8_t blue);

#endif
