#ifndef USB_PORT_H
#define USB_PORT_H

#include <stdint.h>

// GAMEPAD_MODE only: the RP2040's one USB port (J11) serves the Pi or a
// gamepad, whichever is plugged in. See usb_port.c.
typedef enum {
    USB_PORT_DEVICE,  // CDC to the Pi, as on the bench firmware
    USB_PORT_HOST,    // a gamepad (src/gamepad.c)
} usb_port_role_t;

// Starts as a device. Call before stdio_init_all().
void usb_port_init(void);
// Call every control loop; switches roles when nothing answers.
usb_port_role_t usb_port_update(uint32_t now_us);

#endif
