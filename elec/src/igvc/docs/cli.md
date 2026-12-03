# IGVC laptop CLI

`host/igvc_cli.py` stands in for the main controller SBC. It sends drive commands to the peripheral
controller (PC) over USB and shows the PC's telemetry.

## Setup

You need Python 3.10+ and pyserial:

```sh
pip install pyserial
```

Flash the firmware (from `elec/`), then plug the PC into the laptop over USB:

```sh
just flash igvc
```

## Running

From `elec/src/igvc/`:

```sh
python3 host/igvc_cli.py                       # interactive
python3 host/igvc_cli.py --watch               # telemetry only, never commands anything
python3 host/igvc_cli.py --port /dev/ttyACM0   # pick the port yourself
```

| Option | Meaning |
| --- | --- |
| `--port` | Serial port. Without it, the CLI finds the one Pico on USB (vendor ID `0x2E8A`), and exits if it finds none or several. |
| `--period` | Seconds between resent commands, default `0.05`. Must be under `0.2`, the firmware's command timeout. |
| `--watch` | Only print telemetry. Safe to run with the car powered, since it never sends a command. |

## Commands

| Command | Effect |
| --- | --- |
| `drive <steer> <speed>` | Set steering and speed, and start sending. |
| `steer <x>` | Set steering only, and start sending. |
| `speed <x>` | Set speed only, and start sending. |
| `go` | Start sending the current command. The first command of a session homes steering. |
| `zero` | Set steering and speed to 0, and keep sending. Steering holds center, and the motors stop. |
| `stop` | Stop sending. The firmware times out within 200 ms, cuts the motors and resets homing. |
| `status` | Print the latest telemetry and how old it is. |
| `watch` | Print telemetry continuously until you press Enter. |
| `help` | List the commands. |
| `quit`, `q`, `exit` | Stop sending and exit. Ctrl-C and Ctrl-D do the same. |

Values are clamped to `[-1, 1]`:

- **Steering:** `-1` is the left limit, `0` is the homed center, and `+1` is the right limit. The
  limits are ±`STEERING_HALF_RANGE_STEPS` (800) stepper pulses from center.
- **Speed:** the sign is the direction and the magnitude is the PWM duty on SV, shared by both
  motors. Below about `0.06` (0.3 V of 5 V), the BLD-510B doesn't turn the motor.

The CLI resends the current command every `--period` seconds while it's sending, because the firmware stops
everything if no command arrives for 200 ms. Leaving the CLI in any way stops the car.

## Example session

```text
igvc> status                  # check the encoder before moving anything
steer   --   deg  pulses     +0  homing idle  enc raw 3204 adc 2051  magnet ok  range set  link idle  (40 ms ago)
igvc> zero                    # first command: homing starts, the drivetrain stays off
igvc> watch                   # wait for homing to reach "ready", then press Enter
igvc> drive 0 0.2             # straight ahead, slowly
igvc> steer -0.5              # half left, same speed
igvc> speed -0.2              # reverse: about 1 s at zero first, then backwards
igvc> stop                    # stop sending; the car stops
```

## What happens on the car

1. **Homing.** The first valid command of a session (after boot or a timeout) homes steering. The
   firmware turns steering right at 500 Hz until the encoder sits in the right-wall window for
   200 ms, then turns back to the center. The drive motors stay off until homing reaches
   `ready`. Keep sending during homing (`zero` does that), or the timeout cancels it.
2. **Homing failure.** If the encoder becomes invalid, or homing takes more than 15 s, homing
   goes to `failed` and nothing moves. To retry, `stop`, wait for `link idle`, then send a command
   again.
3. **Reversing.** The BLD-510B must stop before its direction changes. A speed with the other sign
   holds the motors at zero for 1 s (`BLDC_REVERSE_DWELL_MS`), then reverses.
4. **Timeout.** 200 ms without a valid command stops steering (the driver is disabled), lets the
   drive motors coast, and resets homing. The status LED (GPIO 25) is on while commands are
   arriving.

## Reading telemetry

The PC sends telemetry every 100 ms, whether or not commands are arriving. The CLI shows it as:

```text
steer  +3.21 deg  pulses   +412  homing ready  enc raw 3170 adc 2120  magnet ok  range set  link active
```

| Field | Meaning |
| --- | --- |
| `steer` | Steering angle from the encoder, in degrees, positive left. `--` before homing, or while the encoder is invalid. |
| `pulses` | Stepper pulses sent since the homed center. These are counted, not measured, so missed steps don't show up here. |
| `homing` | `idle`, `right`, `drain_right`, `center`, `drain_center`, `ready`, or `failed`. |
| `enc raw` | Encoder raw angle (0–4095), converted from the ADC reading. |
| `adc` | Raw ADC reading of the AS5600's OUT pin. Use it to calibrate `kEncoderAdcAtZpos` and `kEncoderAdcAtMpos`. |
| `magnet` | `ok`, `weak`, `strong`, `none` (no magnet detected), or `no i2c` (the status read failed). |
| `range` | `set` once the encoder's start and end positions are programmed over I2C. `NOT SET` means the I2C link isn't working. |
| `link` | `active` while the firmware is receiving commands, `idle` otherwise. |

The encoder counts as valid only when `range` is `set` and `magnet` reads `ok`, `weak` or `strong`.
Homing and the steering angle need a valid encoder.

## Calibrating with `--watch`

With the drivers unpowered, or the car on a stand, run `--watch` and turn the steering by hand:

- Move the steering through its full travel. `adc` should change smoothly and never sit at either
  end of its range. If it does, move `kEncoderZpos` and `kEncoderMpos` further apart.
- Note `enc raw` at each steering stop and at center. Use these values for the homing window
  and the center in `steering_homing.hpp` and `steering_angle.hpp`.
- Turning right should raise `enc raw`, because homing assumes it does.

## Protocol

To talk to the PC from other code, such as the real SBC, reuse `host/igvc_protocol.py`, or see
the frame layout in `README.md`. In short: every frame is COBS-encoded and ends in `0x00`, and
all values are little-endian. A drive command is `0x01, f32 steering, f32 speed`. Telemetry is
16 bytes and starts with `0x02`.

## Tests

From `elec/`, `just test-igvc` runs the firmware's host tests and the Python protocol tests
(`host/test_igvc_protocol.py`).
