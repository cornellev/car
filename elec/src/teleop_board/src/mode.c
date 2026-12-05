#include "mode.h"

#include "hardware/watchdog.h"

// The watchdog scratch registers survive a watchdog reboot but are cleared at power-on.
// scratch[4..7] belong to the SDK and bootrom; 0 and 1 are free.
#define MODE_MAGIC 0x7e1e0b0du

uint8_t teleop_mode        = MODE_VEHICLE;
uint8_t teleop_mode_source = MODE_SOURCE_HOST;

bool mode_valid(uint8_t mode) { return mode < MODE_COUNT; }

void mode_init(void) {
    const uint32_t magic     = watchdog_hw->scratch[0];
    const uint32_t requested = watchdog_hw->scratch[1];
    // Cleared before anything can hang, so a watchdog reset from here on starts in
    // vehicle mode instead of repeating the requested one.
    watchdog_hw->scratch[0] = 0u;
    watchdog_hw->scratch[1] = 0u;
    // scratch[1]: the mode in bits 0-7, its source in bits 8-15
    const uint32_t mode = requested & 0xffu;
    if (watchdog_caused_reboot() && magic == MODE_MAGIC && mode < MODE_COUNT) {
        teleop_mode        = (uint8_t)mode;
        teleop_mode_source = (uint8_t)((requested >> 8) & 0xffu);
    }
}

void mode_reboot_into(uint8_t mode, uint8_t source) {
    watchdog_hw->scratch[0] = MODE_MAGIC;
    watchdog_hw->scratch[1] = (uint32_t)mode | ((uint32_t)source << 8);
    watchdog_reboot(0u, 0u, 0u);
    for (;;) {
    }
}
