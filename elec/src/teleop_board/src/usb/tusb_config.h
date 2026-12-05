#ifndef TUSB_CONFIG_H
#define TUSB_CONFIG_H

// TinyUSB for the gamepad build only (GAMEPAD_MODE): the native USB port is
// either a CDC device for the Pi (stdio_usb) or a host for one HID gamepad,
// switched at run time by src/usb_port.c, so no CFG_TUSB_RHPORT0_MODE. The
// other builds use pico_stdio_usb's device-only config instead. CFG_TUSB_MCU
// and CFG_TUSB_OS come from the SDK.

#define CFG_TUD_ENABLED             1
#define CFG_TUH_ENABLED             1

// Device: what pico_stdio_usb's own config sets.
#define CFG_TUD_CDC                 1
#define CFG_TUD_CDC_RX_BUFSIZE      64
#define CFG_TUD_CDC_TX_BUFSIZE      64
#define CFG_TUD_CDC_EP_BUFSIZE      64
#define CFG_TUD_VENDOR              0  // stdio_usb's reset interface has its own driver

// Host: the DualSense's configuration descriptor (HID plus audio) is over 200
// bytes.
#define CFG_TUH_ENUMERATION_BUFSIZE 512
#define CFG_TUH_HUB                 0
#define CFG_TUH_DEVICE_MAX          1
#define CFG_TUH_HID                 2
#define CFG_TUH_CDC                 0
#define CFG_TUH_MSC                 0
#define CFG_TUH_VENDOR              0
#define CFG_TUH_HID_EPIN_BUFSIZE    64
#define CFG_TUH_HID_EPOUT_BUFSIZE   64

#endif
