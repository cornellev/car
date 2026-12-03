# IGVC peripheral controller

Firmware for the IGVC car's RP2040 peripheral controller (PC), ported from merceves
(`elec/src/merceves` on `erica/merceves`). It drives two BLD-510B BLDC drivers at one shared
speed, steers with a DM542T stepper homed on an AS5600 encoder, and talks to the main controller
over USB. See `docs/architecture.md` for the devices and pin map; every pin, signal level and
encoder calibration constant is in `config.hpp`.

What changed from merceves:

- **Drivetrain**: BLD-510B over SV/BK/EN/F/R instead of a PWM + fwd/back pair. SV is 2 kHz PWM.
  EN, BK and F/R act when low (a V2.0 driver runs with EN low; flip `kBldcRunLevel` for V2.4).
  The driver must stop before F/R changes, so a speed in the other direction holds zero duty
  for `BLDC_REVERSE_DWELL_MS` (1 s) first (`bldc_direction.hpp`). A command timeout cuts the
  duty and drops EN, so the motors coast, which also clears a driver alarm. BK is never used.
  `inverted` in `kDrivetrain` swaps F/R for a mirrored motor.
- **Encoder**: at boot, I2C writes the steering range into ZPOS/MPOS (volatile, never burned) and
  selects the full-range analog output. The angle is then read from OUT on the ADC (GP26) every
  5 ms and mapped back to raw angle counts (`encoder_scale.hpp`), so homing and the angle
  estimate keep merceves' units. Every 100 ms, I2C reads STATUS and checks that the range is still
  programmed, reprogramming it if the chip lost it. The encoder counts as valid only while the
  range is programmed, STATUS reads, and a magnet is detected.
- **Telemetry**: wheel speed is gone (nothing is wired for it); see the layout below.
- Steering motion, pulse generation, homing and COBS framing are unchanged.

## Calibrate before driving

These were measured on merceves and only stand in until measured on the IGVC car:

- `kEncoderZpos`, `kEncoderMpos` (`config.hpp`): raw angles just outside the steering travel. The
  whole travel and the homing window must sit inside, away from the ends, where the output clips.
- `kEncoderAdcAtZpos`, `kEncoderAdcAtMpos` (`config.hpp`): ADC readings with OUT at GND and at
  VDD, after the divider. Telemetry's `adc` field shows the reading.
- Homing's right-wall window (1700–2100) and center (3220) in `steering_homing.hpp` and
  `steering_angle.hpp`, and `STEERING_DEGREES_PER_ENCODER_INCREMENT`.
- `STEERING_HALF_RANGE_STEPS` (800) and the stepper speed and acceleration in `main.cpp`.
- `inverted` per motor, and `BLDC_REVERSE_DWELL_MS`.

Also check that positive steering pulses turn right and raise the raw angle, as homing assumes.

## Homing

Unchanged from merceves: the first valid drive command of a session drives steering right at
500 Hz until the encoder stays in the right-wall window for 200 ms, then back to the center. The
drivetrain stays off until it finishes. Losing the encoder or 15 s without finishing stops homing
(`failed`) until a command timeout and a new session. A command timeout (200 ms without a valid
drive command) stops everything and resets homing.

## Protocol

Every frame is COBS-encoded and ends in `0x00`. All values are little-endian.

`MSG_DRIVE` (`0x01`), host to PC: `f32` steering `[-1, 1]` (±`STEERING_HALF_RANGE_STEPS` from the
homed center), `f32` drivetrain speed `[-1, 1]`. Send at least every 200 ms.

`MSG_TELEMETRY` (`0x02`), PC to host, every 100 ms, 16 bytes decoded:

| Offset | Field | Type |
| --- | --- | --- |
| 0 | Message type (`0x02`) | `u8` |
| 1 | Steering pulses relative to the latest homed center | `i32` |
| 5 | Encoder ADC reading | `u16` |
| 7 | Encoder raw angle 0–4095, from the ADC | `u16` |
| 9 | AS5600 STATUS (bit 5 magnet, 4 weak, 3 strong), 0 if unread | `u8` |
| 10 | Flags: bit 0 STATUS read ok, bit 1 range programmed, bit 2 commands arriving | `u8` |
| 11 | Homing state: 0 idle, 1 right, 2 drain_right, 3 center, 4 drain_center, 5 ready, 6 failed | `u8` |
| 12 | Steering angle, degrees, positive left; NaN until homed or while the encoder is invalid | `f32` |

This isn't merceves' telemetry layout, so merceves' teleop can't read it.

## Laptop CLI

`host/igvc_cli.py` stands in for the main controller. It needs Python 3.10+ and pyserial. For the full guide, see
`docs/cli.md`.

```sh
python3 host/igvc_cli.py           # interactive: drive, steer, speed, go, zero, stop, status, watch
python3 host/igvc_cli.py --watch   # telemetry only, never commands anything
```

While a command is active it resends it every 50 ms. `stop` stops sending, and the firmware's
timeout stops the car. Quitting or Ctrl-C does the same.

## Tests

From `elec/`, `just test-igvc` builds and runs the host tests in `tests/` and the Python protocol
tests in `host/`.
