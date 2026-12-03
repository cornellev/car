#pragma once

#include <algorithm>

// The AS5600's analog OUT sweeps GND to VDD as the raw angle goes from ZPOS to MPOS (clockwise,
// wrapping through 4095 -> 0). This maps an ADC reading of it back to the raw angle, so homing
// and SteeringAngle keep working in the encoder's raw counts.
struct EncoderScale {
    int zpos;         // raw angle at the start of the output range
    int mpos;         // raw angle at the end of the output range
    int adc_at_zpos;  // ADC reading with OUT at GND
    int adc_at_mpos;  // ADC reading with OUT at VDD

    // raw counts from zpos to mpos
    [[nodiscard]] constexpr int span() const { return (mpos - zpos + 4096) % 4096; }

    // readings past either end clamp to it
    [[nodiscard]] constexpr int raw_from_adc(int adc) const {
        const int lo     = std::min(adc_at_zpos, adc_at_mpos);
        const int hi     = std::max(adc_at_zpos, adc_at_mpos);
        const int range  = adc_at_mpos - adc_at_zpos;
        const int offset = ((std::clamp(adc, lo, hi) - adc_at_zpos) * span() + range / 2) / range;
        return (zpos + offset) % 4096;
    }
};
