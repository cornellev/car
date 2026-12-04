#pragma once

#include <array>

#include "pico/stdlib.h"

// pin map from docs/architecture.md

// ---- BLD-510B drivetrain (BLDC0, BLDC1) ----
// every input goes through the PC's 3.3 V -> 5 V level shifter

struct DrivetrainMotor {
    uint sv;   // speed, 1-2 kHz PWM, duty sets the speed
    uint bk;   // brake
    uint en;   // run/stop
    uint fr;   // direction
    bool inverted;  // swap F/R so a positive speed still drives the car forward, for a mirrored motor
};

// BLDC1 is mounted mirrored, so it ran backwards to the commanded speed: checked on the car
constexpr std::array kDrivetrain{
    DrivetrainMotor{.sv = 6, .bk = 7, .en = 8, .fr = 9, .inverted = false},    // BLDC0
    DrivetrainMotor{.sv = 10, .bk = 11, .en = 12, .fr = 13, .inverted = true},  // BLDC1
};

// each input acts when it's pulled to the driver's signal GND, so when the GPIO is low
// EN: a V2.0 driver runs while EN is low. a V2.4 driver runs while EN is high, so flip this for one
constexpr bool kBldcRunLevel     = false;
constexpr bool kBldcBrakeLevel   = false;  // BK low brakes
constexpr bool kBldcReverseLevel = false;  // F/R low turns counterclockwise facing the shaft

// ---- DM542T steering stepper (STEER0) ----

struct SteeringMotor {
    uint pulse;
    uint dir;
    uint enable;  // high enables the driver
};

constexpr SteeringMotor kSteering{.pulse = 14, .dir = 15, .enable = 16};

// ---- AS5600 steering encoder (STEER0_ENC) ----
// wired (SDA GP2, SCL GP3, OUT on GP26) but unused: steering runs open loop

// ---- misc ----

constexpr uint kStatusLed = 25;
