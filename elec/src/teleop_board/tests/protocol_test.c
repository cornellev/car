// Host test for the COBS framing in src/protocol.c. From elec/src/teleop_board:
//   cc -std=c11 -Wall -Wextra -Werror -Isrc tests/protocol_test.c src/protocol.c \
//      -o /tmp/teleop_board_protocol_test && /tmp/teleop_board_protocol_test
#include "protocol.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static size_t encode(const uint8_t* in, size_t length, uint8_t* out) {
    const size_t encoded = cobs_encode(in, length, out);
    for (size_t i = 0; i < encoded; ++i) assert(out[i] != 0u);
    assert(encoded <= PROTO_COBS_MAX(length));
    return encoded;
}

static void round_trip(const uint8_t* in, size_t length) {
    uint8_t encoded[600];
    uint8_t decoded[600];
    const size_t encoded_length = encode(in, length, encoded);
    const int decoded_length    = cobs_decode(encoded, encoded_length, decoded, sizeof(decoded));
    assert(decoded_length == (int)length);
    assert(memcmp(in, decoded, length) == 0);
}

// The same COBS as merceves: its Rust test (auto/teleop/src/protocol.rs, drive_matches_firmware)
// expects exactly these bytes for a MSG_DRIVE of (-0.5, 0.25).
static void test_matches_merceves_bytes(void) {
    uint8_t frame[9] = {0x01};
    proto_put_f32(&frame[1], -0.5f);
    proto_put_f32(&frame[5], 0.25f);
    uint8_t encoded[16];
    const size_t length      = encode(frame, sizeof(frame), encoded);
    const uint8_t expected[] = {0x02, 0x01, 0x01, 0x01, 0x02, 0xbf, 0x01, 0x03, 0x80, 0x3e};
    assert(length == sizeof(expected));
    assert(memcmp(encoded, expected, sizeof(expected)) == 0);
}

static void test_round_trips(void) {
    const uint8_t zeros[5] = {0};
    round_trip(zeros, sizeof(zeros));
    const uint8_t mixed[] = {0x11, 0x00, 0x22, 0x00, 0x00, 0x33};
    round_trip(mixed, sizeof(mixed));
    uint8_t long_run[600];
    for (size_t i = 0; i < sizeof(long_run); ++i) long_run[i] = (uint8_t)(i % 255u + 1u);
    round_trip(long_run, 253);
    round_trip(long_run, 254);
    round_trip(long_run, 255);
    round_trip(long_run, 510);
}

static void test_decode_rejects_malformed(void) {
    uint8_t out[16];
    const uint8_t zero_code[] = {0x00, 0x01};
    assert(cobs_decode(zero_code, sizeof(zero_code), out, sizeof(out)) == -1);
    const uint8_t runs_past_end[] = {0x05, 0x01, 0x02};
    assert(cobs_decode(runs_past_end, sizeof(runs_past_end), out, sizeof(out)) == -1);
    const uint8_t too_long[] = {0x04, 0x01, 0x02, 0x03};
    assert(cobs_decode(too_long, sizeof(too_long), out, 2) == -1);
}

static int push_all(proto_rx_t* rx, const uint8_t* bytes, size_t length, proto_packet_t* last) {
    int frames = 0;
    for (size_t i = 0; i < length; ++i) {
        if (proto_rx_push(rx, bytes[i], last)) frames++;
    }
    return frames;
}

static void test_encode_and_receive(void) {
    uint8_t payload[PROTO_DRIVE_PAYLOAD];
    proto_put_f32(&payload[0], 12.5f);
    proto_put_f32(&payload[4], 1.25f);
    proto_put_f32(&payload[8], 0.0f);  // zeros, so COBS has something to stuff
    uint8_t frame[PROTO_MAX_ENCODED];
    const size_t length =
        proto_encode(PROTO_TYPE_DRIVE, payload, sizeof(payload), frame, sizeof(frame));
    assert(length > 0u && frame[length - 1u] == 0x00u);

    proto_rx_t rx;
    proto_rx_init(&rx);
    proto_packet_t packet;
    // a partial frame and a spare delimiter first, as after plugging in mid-stream
    const uint8_t noise[] = {0x07, 0x33, 0x00, 0x00};
    assert(push_all(&rx, noise, sizeof(noise), &packet) == 0);
    assert(rx.bad_frames == 1u);
    assert(push_all(&rx, frame, length, &packet) == 1);
    assert(packet.type == PROTO_TYPE_DRIVE && packet.length == PROTO_DRIVE_PAYLOAD);
    assert(proto_get_f32(&packet.payload[0]) == 12.5f);
    assert(proto_get_f32(&packet.payload[4]) == 1.25f);
    assert(proto_get_f32(&packet.payload[8]) == 0.0f);
}

static void test_dropped_byte_loses_one_frame(void) {
    uint8_t payload[PROTO_TELEMETRY_PAYLOAD];
    for (size_t i = 0; i < sizeof(payload); ++i) payload[i] = (uint8_t)i;
    uint8_t frame[PROTO_MAX_ENCODED];
    const size_t length =
        proto_encode(PROTO_TYPE_TELEMETRY, payload, sizeof(payload), frame, sizeof(frame));
    proto_rx_t rx;
    proto_rx_init(&rx);
    proto_packet_t packet;
    // the frame minus one byte in the middle, then the whole frame
    uint8_t damaged[PROTO_MAX_ENCODED];
    memcpy(damaged, frame, length / 2u);
    memcpy(&damaged[length / 2u], &frame[length / 2u + 1u], length - length / 2u - 1u);
    int frames = push_all(&rx, damaged, length - 1u, &packet);
    // COBS may still decode it, but never to the full telemetry length
    assert(frames == 0 || packet.length != PROTO_TELEMETRY_PAYLOAD);
    frames = push_all(&rx, frame, length, &packet);
    assert(frames == 1 && packet.length == PROTO_TELEMETRY_PAYLOAD);
    assert(memcmp(packet.payload, payload, sizeof(payload)) == 0);
}

static void test_overlong_frame_is_dropped(void) {
    proto_rx_t rx;
    proto_rx_init(&rx);
    proto_packet_t packet;
    for (size_t i = 0; i < PROTO_MAX_ENCODED * 2u; ++i) assert(!proto_rx_push(&rx, 0x05, &packet));
    assert(!proto_rx_push(&rx, 0x00, &packet));
    assert(rx.bad_frames == 1u);
}

static void test_field_helpers(void) {
    uint8_t bytes[4];
    proto_put_f32(bytes, -3.0f);
    assert(bytes[0] == 0x00 && bytes[1] == 0x00 && bytes[2] == 0x40 && bytes[3] == 0xc0);
    assert(proto_get_f32(bytes) == -3.0f);
    proto_put_f32(bytes, NAN);
    assert(isnan(proto_get_f32(bytes)));
    proto_put_u16(bytes, 0xBEEF);
    assert(bytes[0] == 0xEF && bytes[1] == 0xBE && proto_get_u16(bytes) == 0xBEEF);
}

int main(void) {
    test_matches_merceves_bytes();
    test_round_trips();
    test_decode_rejects_malformed();
    test_encode_and_receive();
    test_dropped_byte_loses_one_frame();
    test_overlong_frame_is_dropped();
    test_field_helpers();
    puts("protocol tests passed");
    return 0;
}
