#ifndef PROTOCOL_H
#define PROTOCOL_H

// USB CDC framing, the same as the merceves board (elec/src/merceves):
// every frame is COBS-encoded and ends in a 0x00 byte, so a dropped byte only
// loses one frame. Decoded, a frame is [type u8][payload]. All multi-byte values
// are little-endian, floats are IEEE-754 f32. There's no checksum: USB CRC-checks
// every packet and resends bad ones, and each type has a fixed length, so a frame
// that lost or gained bytes is dropped. The message layouts are in README.md.

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

// Payload bytes after the type byte.
#define PROTO_VERSION 5u  // in telemetry; 4 = COBS framing, SI floats; 5 = modes (byte 46, MODE)
#define PROTO_DRIVE_PAYLOAD \
    12u  // f32 steering deg (+ = left), f32 speed m/s, f32 brake 0..1 (bench: -1..1 rate)
#define PROTO_FAILSAFE_PAYLOAD   1u   // uint8 reason (1 = operator controller lost)
#define PROTO_CLUTCH_PAYLOAD     1u   // uint8 0 = release, 1 = engage (bench and calibration mode)
#define PROTO_STEER_TRIM_PAYLOAD 4u   // f32 degrees to shift 0 deg, + = left
#define PROTO_MODE_PAYLOAD       1u   // uint8 MODE_* (src/mode.h)
#define PROTO_TELEMETRY_PAYLOAD  48u  // layout in README.md
#define PROTO_MAX_PAYLOAD        PROTO_TELEMETRY_PAYLOAD

#define PROTO_TYPE_DRIVE      0x01u  // host: steering deg, speed m/s, brake fraction
#define PROTO_TYPE_TELEMETRY  0x02u  // board, TELEMETRY_HZ
#define PROTO_TYPE_FAILSAFE   0x03u  // host asks for failsafe braking (payload: reason)
#define PROTO_TYPE_CLUTCH     0x04u  // bench and calibration mode only: engage/release
#define PROTO_TYPE_STEER_TRIM 0x05u  // shift steering 0 deg (payload: f32 degree step)
#define PROTO_TYPE_MODE       0x06u  // reboot into a mode, only when stopped (payload: u8)

// Worst-case COBS size of n bytes, without the trailing 0x00 (cobs.hpp's max_encoded_size).
#define PROTO_COBS_MAX(n) ((n) + (n) / 254u + 1u)
// Longest encoded frame, with its trailing 0x00. Longer runs between 0x00 bytes are garbage.
#define PROTO_MAX_ENCODED (PROTO_COBS_MAX(1u + PROTO_MAX_PAYLOAD) + 1u)

typedef struct {
    uint8_t type;
    uint8_t length;
    uint8_t payload[PROTO_MAX_PAYLOAD];
} proto_packet_t;

typedef struct {
    uint8_t data[PROTO_MAX_ENCODED];
    size_t length;
    bool overflow;  // the frame in progress ran past PROTO_MAX_ENCODED; dropped at its 0x00
    uint32_t good_frames;
    uint32_t bad_frames;
} proto_rx_t;

// COBS, as in elec/src/merceves/cobs.hpp. encode: out needs PROTO_COBS_MAX(in_length)
// bytes; returns the encoded length without the trailing 0x00. decode: in is one frame
// without its 0x00; returns the decoded length, or -1 if it's malformed or doesn't fit.
size_t cobs_encode(const uint8_t* in, size_t in_length, uint8_t* out);
int cobs_decode(const uint8_t* in, size_t in_length, uint8_t* out, size_t out_capacity);

void proto_rx_init(proto_rx_t* rx);
// Feeds one received byte. Returns true when it completed a frame, which is then in
// *packet. The receiver only checks framing; the caller checks type and length.
bool proto_rx_push(proto_rx_t* rx, uint8_t byte, proto_packet_t* packet);
// Writes one frame, trailing 0x00 included. Returns its length, or 0 if it doesn't fit.
size_t proto_encode(uint8_t type, const uint8_t* payload, uint8_t payload_length, uint8_t* output,
                    size_t output_capacity);

// Little-endian field helpers.
void proto_put_u16(uint8_t* out, uint16_t value);
void proto_put_u32(uint8_t* out, uint32_t value);
void proto_put_f32(uint8_t* out, float value);
uint16_t proto_get_u16(const uint8_t* in);
float proto_get_f32(const uint8_t* in);

#endif
