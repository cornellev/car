#pragma once

#include <array>

#include "chuds/mcp_transport.hpp"

// TEST_LED on 12 and a second LED on 17
constexpr std::array<unsigned, 2> kStatusLeds{12, 17};

// mcp251863 can-fd controller spi wiring, per the SPI_2_CANFD_V1.2 schematic
constexpr chuds::McpPins kMcpPins{
    .sck  = 22,
    .mosi = 23,
    .miso = 20,
    .cs   = 21,
    .stby = 24,
    .nint = 25,
};
