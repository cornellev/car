#include "mode.h"

#include "hardware/watchdog.h"

// The watchdog scratch registers survive a watchdog reboot but are cleared at power-on.
// scratch[4..7] belong to the SDK and bootrom; 0 and 1 are free.
#define MODE_MAGIC 0x7e1e0b0du

uint8_t teleop_mode = MODE_VEHICLE;

bool mode_valid(uint8_t mode) { return mode < MODE_COUNT; }

void mode_init(void) {
    const uint32_t magic     = watchdog_hw->scratch[0];
    const uint32_t requested = watchdog_hw->scratch[1];
    // Cleared before anything can hang, so a watchdog reset from here on starts in
    // vehicle mode instead of repeating the requested one.
    watchdog_hw->scratch[0] = 0u;
    watchdog_hw->scratch[1] = 0u;
    if (watchdog_caused_reboot() && magic == MODE_MAGIC && requested < MODE_COUNT) {
        teleop_mode = (uint8_t)requested;
    }
}

void mode_reboot_into(uint8_t mode) {
    watchdog_hw->scratch[0] = MODE_MAGIC;
    watchdog_hw->scratch[1] = mode;
    watchdog_reboot(0u, 0u, 0u);
    for (;;) {
    }
}
