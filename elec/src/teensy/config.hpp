#pragma once

#include "chuds/mcp_transport.hpp"

// one color of the rgb status LED, common anode, so it lights while the pin is low
constexpr unsigned kStatusLed = 16;

// wheel-speed pulse inputs, published as telemetry
constexpr unsigned kRpm1 = 19;
constexpr unsigned kRpm2 = 21;

// steering and brake sensors on adc inputs, published as raw counts
constexpr unsigned kSteeringAdc = 28;
constexpr unsigned kBrakeAdc    = 29;

// mcp251863 can-fd controller spi wiring, per the CEVTeensy v1.3 PcbDoc pad nets
constexpr chuds::McpPins kMcpPins{
    .sck  = 2,
    .mosi = 3,
    .miso = 0,
    .cs   = 1,
    .stby = 4,
    .nint = 5,
};
