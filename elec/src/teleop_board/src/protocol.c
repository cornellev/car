#include "protocol.h"

#include <string.h>

_Static_assert(sizeof(float) == 4u, "frames carry IEEE-754 f32");

size_t cobs_encode(const uint8_t* in, size_t in_length, uint8_t* out) {
    size_t code_at = 0u;
    size_t written = 1u;
    uint8_t code   = 1u;
    for (size_t i = 0u; i < in_length; ++i) {
        const uint8_t byte = in[i];
        if (byte != 0u) {
            out[written++] = byte;
            code++;
        }
        if (byte == 0u || code == 0xFFu) {
            out[code_at] = code;
            code_at      = written++;
            code         = 1u;
        }
    }
    out[code_at] = code;
    return written;
}

int cobs_decode(const uint8_t* in, size_t in_length, uint8_t* out, size_t out_capacity) {
    size_t read    = 0u;
    size_t written = 0u;
    while (read < in_length) {
        const uint8_t code = in[read++];
        if (code == 0u || read + code - 1u > in_length) return -1;
        for (uint8_t i = 1u; i < code; ++i) {
            if (in[read] == 0u || written == out_capacity) return -1;
            out[written++] = in[read++];
        }
        if (code < 0xFFu && read < in_length) {
            if (written == out_capacity) return -1;
            out[written++] = 0u;
        }
    }
    return (int)written;
}

void proto_rx_init(proto_rx_t* rx) { memset(rx, 0, sizeof(*rx)); }

bool proto_rx_push(proto_rx_t* rx, uint8_t byte, proto_packet_t* packet) {
    if (byte != 0x00u) {
        if (rx->length < sizeof(rx->data)) {
            rx->data[rx->length++] = byte;
        } else {
            rx->overflow = true;
        }
        return false;
    }

    // A 0x00 ends the frame in progress. Back-to-back delimiters are an empty frame: skip it.
    const size_t length = rx->length;
    const bool overflow = rx->overflow;
    rx->length          = 0u;
    rx->overflow        = false;
    if (length == 0u && !overflow) return false;

    uint8_t decoded[1u + PROTO_MAX_PAYLOAD];
    const int decoded_length =
        overflow ? -1 : cobs_decode(rx->data, length, decoded, sizeof(decoded));
    if (decoded_length < 1) {
        rx->bad_frames++;
        return false;
    }
    packet->type   = decoded[0];
    packet->length = (uint8_t)(decoded_length - 1);
    memcpy(packet->payload, &decoded[1], packet->length);
    rx->good_frames++;
    return true;
}

size_t proto_encode(uint8_t type, const uint8_t* payload, uint8_t payload_length, uint8_t* output,
                    size_t output_capacity) {
    if (payload_length > PROTO_MAX_PAYLOAD) return 0u;
    if (payload_length != 0u && payload == NULL) return 0u;
    const size_t frame_length = 1u + payload_length;
    if (output_capacity < PROTO_COBS_MAX(frame_length) + 1u) return 0u;

    uint8_t frame[1u + PROTO_MAX_PAYLOAD];
    frame[0] = type;
    if (payload_length != 0u) memcpy(&frame[1], payload, payload_length);
    const size_t encoded_length = cobs_encode(frame, frame_length, output);
    output[encoded_length]      = 0x00u;
    return encoded_length + 1u;
}

void proto_put_u16(uint8_t* out, uint16_t value) {
    out[0] = (uint8_t)(value & 0xFFu);
    out[1] = (uint8_t)(value >> 8);
}

void proto_put_u32(uint8_t* out, uint32_t value) {
    proto_put_u16(out, (uint16_t)(value & 0xFFFFu));
    proto_put_u16(&out[2], (uint16_t)(value >> 16));
}

void proto_put_f32(uint8_t* out, float value) {
    uint32_t bits;
    memcpy(&bits, &value, sizeof(bits));
    proto_put_u32(out, bits);
}

uint16_t proto_get_u16(const uint8_t* in) {
    return (uint16_t)((uint16_t)in[0] | ((uint16_t)in[1] << 8));
}

float proto_get_f32(const uint8_t* in) {
    const uint32_t bits = (uint32_t)in[0] | ((uint32_t)in[1] << 8) | ((uint32_t)in[2] << 16) |
                          ((uint32_t)in[3] << 24);
    float value;
    memcpy(&value, &bits, sizeof(value));
    return value;
}
