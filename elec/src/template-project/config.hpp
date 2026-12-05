#pragma once

#include "chuds/mcp_transport.hpp"
#include "pico/stdlib.h"

// the pico's onboard LED, blinked while the firmware runs
constexpr unsigned kStatusLed = PICO_DEFAULT_LED_PIN;

// mcp251863 can-fd controller spi wiring, todo set from the pcb
constexpr chuds::McpPins kMcpPins{
    .sck  = 18,
    .mosi = 19,
    .miso = 16,
    .cs   = 17,
    .stby = 15,
    .nint = 20,
};
