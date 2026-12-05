#include <stdint.h>

#include "config.h"
#include "gamepad_control.h"
#include "hal.h"
#include "hardware/watchdog.h"
#include "protocol.h"
#include "rpm.h"
#include "usb_port.h"
#include "vehicle.h"

#define MPH_TO_METERS_PER_SECOND 0.44704f

// Telemetry payload, after the type byte; the table in README.md matches these offsets.
static uint8_t make_telemetry(uint8_t* payload) {
    const vehicle_state_t* state = vehicle_state();
    proto_put_f32(&payload[0], state->steering_deg);  // unclamped, + = left
    proto_put_f32(&payload[4], state->brake_percent / 100.0f);
    for (uint i = 0; i < RPM_WHEEL_COUNT; ++i) {
        proto_put_f32(&payload[8u + 4u * i], state->wheel_rpm[i] / 60.0f);  // rot/s
    }
    proto_put_f32(&payload[24], state->speed_mph * MPH_TO_METERS_PER_SECOND);
    proto_put_f32(&payload[28], state->throttle_duty_percent / 100.0f);
    proto_put_u16(&payload[32], state->status);
    proto_put_f32(&payload[34], state->steering_voltage);
    proto_put_f32(&payload[38], state->brake_voltage);
    proto_put_u32(&payload[42], (uint32_t)state->brake_steps);
    payload[46] = teleop_mode;
    payload[47] = (uint8_t)PROTO_VERSION;
    return PROTO_TELEMETRY_PAYLOAD;
}

int main(void) {
    mode_init();  // first: everything below may depend on the mode
    hal_init();
    rpm_init();
    vehicle_init();
    watchdog_enable(2000u, true);

    gamepad_control_init();
    proto_rx_t receiver;
    proto_rx_init(&receiver);
    uint32_t last_telemetry_us = hal_time_us();
    uint32_t last_loop_us      = hal_time_us();

    for (;;) {
        // J11 is a host's link (Pi or Jetson) or a gamepad's, whichever is plugged in.
        const bool host_port = usb_port_update(hal_time_us()) == USB_PORT_DEVICE;
        if (host_port)
            hal_led_set(false);
        else
            gamepad_control_update(hal_time_us());
        if (host_port) {
            int input = hal_usb_read_byte();
            while (input >= 0) {
                proto_packet_t packet;
                if (proto_rx_push(&receiver, (uint8_t)input, &packet)) {
                    vehicle_accept_packet(&packet, hal_time_us());
                }
                input = hal_usb_read_byte();
            }
        }

        uint32_t now_us = hal_time_us();
        vehicle_update(now_us);

        if (host_port && hal_usb_connected() &&
            (uint32_t)(now_us - last_telemetry_us) >= TELEMETRY_PERIOD_US) {
            uint8_t payload[PROTO_TELEMETRY_PAYLOAD];
            uint8_t frame[PROTO_MAX_ENCODED];
            const uint8_t payload_length = make_telemetry(payload);
            const size_t frame_length =
                proto_encode(PROTO_TYPE_TELEMETRY, payload, payload_length, frame, sizeof(frame));
            if (frame_length != 0u) hal_usb_write(frame, frame_length);
            last_telemetry_us = now_us;
        }

        watchdog_update();
        now_us                 = hal_time_us();
        const uint32_t elapsed = now_us - last_loop_us;
        if (elapsed < CONTROL_PERIOD_US) hal_sleep_us(CONTROL_PERIOD_US - elapsed);
        last_loop_us = hal_time_us();
    }
}
