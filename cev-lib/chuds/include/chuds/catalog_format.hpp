#pragma once

#include <cinttypes>
#include <cstdio>
#include <span>
#include <utility>

#include "chuds/catalog.hpp"
#include "chuds/message.hpp"

namespace chuds {

// write one readable line for m into out, truncated to fit
// returns the length snprintf would have written
inline int format_message(const Message& m, std::span<char> out) {
    if (const auto b = read_stop(m)) {
        return std::snprintf(out.data(), out.size(), "stop severity %d from 0x%02x reason %d",
                             b->severity, b->sender, std::to_underlying(b->reason));
    }
    if (const auto b = catalog_body<BodyState>(m)) {
        return std::snprintf(out.data(), out.size(), "body state 0x%02x", b->raw());
    }
    if (const auto b = catalog_body<front_aux::Telemetry>(m)) {
        return std::snprintf(out.data(), out.size(),
                             "front_aux rpm %d/%d steering %d at %" PRIu32 " us", b->rpm_left,
                             b->rpm_right, b->steering, b->ts);
    }
    if (const auto b = catalog_body<StatusBlink>(m)) {
        return std::snprintf(out.data(), out.size(), "status blink %d ms to 0x%02x",
                             b->half_period_ms, b->node);
    }
    if (const auto b = catalog_body<back_aux::Telemetry>(m)) {
        return std::snprintf(out.data(), out.size(),
                             "back_aux rpm %d/%d brake %d at %" PRIu32 " us", b->rpm_left,
                             b->rpm_right, b->brake, b->ts);
    }
    if (const auto b = catalog_body<joulemeter::Telemetry>(m)) {
        return std::snprintf(out.data(), out.size(),
                             "joulemeter %.2f V %.2f A %.1f W %.1f J at %" PRIu32 " us", b->voltage,
                             b->current, b->power, b->energy, b->ts);
    }
    if (const auto b = catalog_body<teensy::Telemetry>(m)) {
        return std::snprintf(out.data(), out.size(),
                             "teensy rpm %d/%d steering %d brake %d at %" PRIu32 " us", b->rpm1,
                             b->rpm2, b->steering, b->brake, b->ts);
    }
    // not in the catalog, or its frame length does not match
    return std::snprintf(out.data(), out.size(), "band %d subaddress 0x%02x, %d body bytes",
                         std::to_underlying(m.band), m.subaddress, m.body_len);
}

// print one line for m to stdout
inline void print_message(const Message& m) {
    char line[96];
    format_message(m, line);
    std::printf("%s\n", line);
}

}  // namespace chuds
