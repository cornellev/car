#include "gamepad.h"

#include <math.h>
#include <string.h>

#include "config.h"
#include "tusb.h"

// Wired Sony pads only: both send a fixed-layout input report (ID 1) every
// ~4 ms, so no HID report-descriptor parsing is needed. Over the cable a
// DualShock 4 and a DualSense are plain HID devices; Bluetooth needs a radio
// the board doesn't have.
typedef enum {
    PAD_NONE = 0,
    PAD_DS4,
    PAD_DUALSENSE,
} pad_type_t;

#define SONY_VID             0x054Cu
#define REPORT_ID_INPUT      1u
#define DS4_REPORT_ID_OUTPUT 5u
#define DS5_REPORT_ID_OUTPUT 2u
#define DS4_OUTPUT_LENGTH    31u
#define DS5_OUTPUT_LENGTH    47u

static pad_type_t pad_type;
static uint8_t pad_address;
static uint8_t pad_instance;
static gamepad_state_t pad;
static uint32_t last_report_us;
static bool report_seen;

static uint8_t rumble_level;
static uint8_t lightbar[3];
static bool output_dirty;

static pad_type_t identify(uint16_t vid, uint16_t pid) {
    if (vid != SONY_VID) return PAD_NONE;
    switch (pid) {
        case 0x05C4u:  // DualShock 4 (CUH-ZCT1)
        case 0x09CCu:  // DualShock 4 (CUH-ZCT2)
            return PAD_DS4;
        case 0x0CE6u:  // DualSense
        case 0x0DF2u:  // DualSense Edge
            return PAD_DUALSENSE;
        default: return PAD_NONE;
    }
}

static float stick(uint8_t raw) {
    const float value = ((float)raw - 128.0f) / 127.0f;
    return value < -1.0f ? -1.0f : value > 1.0f ? 1.0f : value;
}

// Hat: 0 = N, clockwise to 7 = NW, 8 = released.
static uint16_t dpad_buttons(uint8_t hat) {
    static const uint16_t directions[8] = {
        GAMEPAD_BTN_DPAD_UP,    GAMEPAD_BTN_DPAD_UP | GAMEPAD_BTN_DPAD_RIGHT,
        GAMEPAD_BTN_DPAD_RIGHT, GAMEPAD_BTN_DPAD_DOWN | GAMEPAD_BTN_DPAD_RIGHT,
        GAMEPAD_BTN_DPAD_DOWN,  GAMEPAD_BTN_DPAD_DOWN | GAMEPAD_BTN_DPAD_LEFT,
        GAMEPAD_BTN_DPAD_LEFT,  GAMEPAD_BTN_DPAD_UP | GAMEPAD_BTN_DPAD_LEFT,
    };
    return hat < 8u ? directions[hat] : 0u;
}

// Both pads share this layout for the face/menu bytes: low nibble hat, then
// Square, Cross, Circle, Triangle; next byte L1, R1, L2, R2, Share/Create,
// Options, L3, R3.
static uint16_t parse_buttons(uint8_t face, uint8_t menu) {
    return dpad_buttons(face & 0x0Fu) | ((face & 0x10u) ? GAMEPAD_BTN_WEST : 0u) |
           ((face & 0x20u) ? GAMEPAD_BTN_SOUTH : 0u) | ((face & 0x40u) ? GAMEPAD_BTN_EAST : 0u) |
           ((face & 0x80u) ? GAMEPAD_BTN_NORTH : 0u) | ((menu & 0x10u) ? GAMEPAD_BTN_SELECT : 0u) |
           ((menu & 0x20u) ? GAMEPAD_BTN_START : 0u);
}

// report[0] is the report ID. DS4: LX LY RX RY face menu PS L2 R2.
// DualSense: LX LY RX RY L2 R2 counter face menu PS.
static void parse_report(const uint8_t* report, uint16_t length) {
    if (length < 11u || report[0] != REPORT_ID_INPUT) return;
    const uint8_t* data = &report[1];
    uint8_t face, menu, l2, r2;
    if (pad_type == PAD_DS4) {
        face = data[4];
        menu = data[5];
        l2   = data[7];
        r2   = data[8];
    } else {
        l2   = data[4];
        r2   = data[5];
        face = data[7];
        menu = data[8];
    }
    pad.steer       = stick(data[0]);
    pad.brake_stick = -stick(data[3]);  // Y reads 0 pushed up
    pad.brake       = (float)l2 / 255.0f;
    pad.throttle    = (float)r2 / 255.0f;
    pad.buttons     = parse_buttons(face, menu);
    last_report_us  = time_us_32();
    report_seen     = true;
}

static void send_output(void) {
    uint8_t report[DS5_OUTPUT_LENGTH];
    memset(report, 0, sizeof(report));
    bool sent;
    if (pad_type == PAD_DS4) {
        report[0] = 0x03u;         // set rumble, set LED
        report[3] = rumble_level;  // right (light) motor
        report[4] = rumble_level;  // left (heavy) motor
        report[5] = lightbar[0];
        report[6] = lightbar[1];
        report[7] = lightbar[2];
        sent      = tuh_hid_send_report(pad_address, pad_instance, DS4_REPORT_ID_OUTPUT, report,
                                        DS4_OUTPUT_LENGTH);
    } else {
        report[0] = 0x03u;         // compatible vibration, haptics select
        report[1] = 0x04u;         // lightbar color
        report[2] = rumble_level;  // right motor
        report[3] = rumble_level;  // left motor
        // Take the lightbar over from the pad's own blue pulse; newer
        // firmware also wants the rumble bit here.
        report[38] = 0x02u | 0x04u;
        report[41] = 0x02u;
        report[44] = lightbar[0];
        report[45] = lightbar[1];
        report[46] = lightbar[2];
        sent       = tuh_hid_send_report(pad_address, pad_instance, DS5_REPORT_ID_OUTPUT, report,
                                         DS5_OUTPUT_LENGTH);
    }
    // Busy with the previous one: try again next task.
    if (sent) output_dirty = false;
}

void gamepad_init(void) {
    // src/usb_port.c starts and stops the host stack.
    memset(&pad, 0, sizeof(pad));
    pad_type = PAD_NONE;
}

void gamepad_task(uint32_t now_us) {
    (void)now_us;
    tuh_task();
    if (pad_type != PAD_NONE && output_dirty) send_output();
}

gamepad_state_t gamepad_state(uint32_t now_us) {
    gamepad_state_t state = pad;
    state.connected       = pad_type != PAD_NONE && report_seen &&
                            (uint32_t)(now_us - last_report_us) <= GAMEPAD_REPORT_TIMEOUT_US;
    if (!state.connected) {
        memset(&state, 0, sizeof(state));
    }
    return state;
}

void gamepad_set_rumble(float strength) {
    if (!isfinite(strength) || strength < 0.0f) strength = 0.0f;
    if (strength > 1.0f) strength = 1.0f;
    const uint8_t level = (uint8_t)lroundf(strength * 255.0f);
    if (level != rumble_level) {
        rumble_level = level;
        output_dirty = true;
    }
}

void gamepad_set_lightbar(uint8_t red, uint8_t green, uint8_t blue) {
    if (red != lightbar[0] || green != lightbar[1] || blue != lightbar[2]) {
        lightbar[0]  = red;
        lightbar[1]  = green;
        lightbar[2]  = blue;
        output_dirty = true;
    }
}

// TinyUSB callbacks, run from tuh_task().

void tuh_hid_mount_cb(uint8_t dev_addr, uint8_t instance, uint8_t const* desc_report,
                      uint16_t desc_len) {
    (void)desc_report;
    (void)desc_len;
    uint16_t vid = 0u, pid = 0u;
    tuh_vid_pid_get(dev_addr, &vid, &pid);
    const pad_type_t type = identify(vid, pid);
    if (type == PAD_NONE || pad_type != PAD_NONE) return;
    pad_type     = type;
    pad_address  = dev_addr;
    pad_instance = instance;
    report_seen  = false;
    output_dirty = true;  // apply the current rumble and lightbar
    tuh_hid_receive_report(dev_addr, instance);
}

void tuh_hid_umount_cb(uint8_t dev_addr, uint8_t instance) {
    if (pad_type != PAD_NONE && dev_addr == pad_address && instance == pad_instance) {
        pad_type    = PAD_NONE;
        report_seen = false;
    }
}

void tuh_hid_report_received_cb(uint8_t dev_addr, uint8_t instance, uint8_t const* report,
                                uint16_t len) {
    if (pad_type == PAD_NONE || dev_addr != pad_address || instance != pad_instance) return;
    parse_report(report, len);
    tuh_hid_receive_report(dev_addr, instance);
}
