#pragma once

#include <cstdint>

#include "chuds/mcp_transport.hpp"
#include "pico/stdlib.h"

// the pico's onboard LED, blinked while the firmware runs
constexpr unsigned kStatusLed = PICO_DEFAULT_LED_PIN;

// adc pins, gpio 26-29
constexpr unsigned kVoltageAdc = 26;
constexpr unsigned kCurrentAdc = 27;

// rp2040 12-bit adc
constexpr float kAdcVref      = 3.3f;
constexpr float kAdcCountsMax = 4095.0f;

// bus voltage sensed through a divider: v_bus = v_adc * kVoltageDividerRatio
// r13 115k over r14 5k per the Joulemeter_V1.4 bom, full scale 79.2 v
constexpr float kVoltageDividerRatio = (115'000.0f + 5'000.0f) / 5'000.0f;

// i = (v_adc - kCurrentZeroVolts) / kCurrentVoltsPerAmp, ina293 x1 at 20 v/v
// 1 mohm shunt per the Joulemeter V1.4 PDR, so 20 mv/a and 165 a full scale
// zero from one point on the car, 2026-12-06: supply 1.33 a, adc 36.8 mv
constexpr float kCurrentZeroVolts   = 0.0102f;
constexpr float kCurrentVoltsPerAmp = 0.001f * 20.0f;

// how often to report period averages and the running total over can
constexpr std::uint32_t kReportPeriodMs = 500;

// mcp251863 can-fd controller spi wiring, per the Joulemeter_V1.4 schematic
constexpr chuds::McpPins kMcpPins{
    .sck  = 10,
    .mosi = 11,
    .miso = 8,
    .cs   = 9,
    .stby = 12,
    .nint = 13,
};
