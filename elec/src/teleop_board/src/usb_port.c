#include "usb_port.h"

#include <stdbool.h>

#include "config.h"
#include "host/hcd.h"
#include "pico/stdio_usb.h"
#include "tusb.h"

// The Pi and a gamepad look alike on the wire until one of them acts: as a
// host the Pi just pulls D+/D- low, which is what an empty host port does
// too. So the port takes turns. As a device it waits USB_PORT_DEVICE_WINDOW_US
// for the Pi to enumerate it; as a host it waits USB_PORT_HOST_WINDOW_US for a
// device to pull D+ up. Whichever shows up keeps the port until it has been
// gone that long again. While the port is a device with a gamepad on it, both
// ends just pull D+ up and wait for a host, which does no harm.
//
// stdio_usb (pico_stdio_usb, with its 1200-baud reset for flash.sh) runs the
// device side; it is built with PICO_STDIO_USB_ENABLE_TINYUSB_INIT=0 so this
// file owns starting and stopping TinyUSB.

static usb_port_role_t role;
static uint32_t partner_seen_us;

static void start(usb_port_role_t new_role, uint32_t now_us) {
    const tusb_rhport_init_t init = {
        .role  = new_role == USB_PORT_HOST ? TUSB_ROLE_HOST : TUSB_ROLE_DEVICE,
        .speed = TUSB_SPEED_AUTO,
    };
    tusb_init(0, &init);
    role            = new_role;
    partner_seen_us = now_us;
}

static bool partner_present(void) {
    // A device that's attached but still enumerating counts. So does a host
    // that has sent its first setup packet (tud_connected), even before it
    // configures the board: macOS can take longer than the device window to
    // get there. Unplugging the host looks like a suspended bus to the device
    // side.
    if (role == USB_PORT_HOST) return hcd_port_connect_status(0);
    return tud_connected() && !tud_suspended();
}

void usb_port_init(void) { start(USB_PORT_DEVICE, time_us_32()); }

usb_port_role_t usb_port_update(uint32_t now_us) {
    const uint32_t window_us =
        role == USB_PORT_HOST ? USB_PORT_HOST_WINDOW_US : USB_PORT_DEVICE_WINDOW_US;
    if (partner_present()) {
        partner_seen_us = now_us;
    } else if ((uint32_t)(now_us - partner_seen_us) >= window_us) {
        if (role == USB_PORT_DEVICE) {
            // stdio_usb expects TinyUSB stopped first.
            tud_deinit(0);
            stdio_usb_deinit();
            start(USB_PORT_HOST, now_us);
        } else {
            tuh_deinit(0);  // runs the gamepad's unmount callback
            start(USB_PORT_DEVICE, now_us);
            stdio_usb_init();
        }
    }
    return role;
}
