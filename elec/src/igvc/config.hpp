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

// todo check on the car whether one motor is mounted mirrored and needs inverted = true
constexpr std::array kDrivetrain{
    DrivetrainMotor{.sv = 6, .bk = 7, .en = 8, .fr = 9, .inverted = false},     // BLDC0
    DrivetrainMotor{.sv = 10, .bk = 11, .en = 12, .fr = 13, .inverted = false},  // BLDC1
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
// I2C only programs it; the angle comes from its analog OUT, through a divider, on the ADC

constexpr uint kEncoderSdaPin = 2;  // I2C1
constexpr uint kEncoderSclPin = 3;  // I2C1
constexpr uint kEncoderAdcPin = 26;  // ADC0

// the output range in raw angle counts (0-4095, increasing clockwise), written at every boot.
// OUT sweeps GND to VDD from kEncoderZpos to kEncoderMpos, so the whole steering travel and the
// homing window in steering_homing.hpp must sit inside it, away from the ends.
// todo measure on the igvc steering; these are merceves' walls (left 3006, right 1700-2100) with margin
constexpr int kEncoderZpos = 2950;
constexpr int kEncoderMpos = 2150;

// ADC readings with OUT at GND and at VDD, after the divider. todo measure
constexpr int kEncoderAdcAtZpos = 0;
constexpr int kEncoderAdcAtMpos = 4095;

// ---- misc ----

constexpr uint kStatusLed = 25;
