# IGVC peripheral controller

Firmware for the IGVC car's RP2040 peripheral controller (PC), ported from merceves
(`elec/src/merceves` on `erica/merceves`). It drives two BLD-510B BLDC drivers at one shared
speed, steers with a DM542T stepper open loop, and talks to the main controller over USB in plain text.
See `docs/architecture.md` for the devices and pin map; every pin and signal level is in
`config.hpp`.

What changed from merceves:

- **Drivetrain**: BLD-510B over SV/BK/EN/F/R instead of a PWM + fwd/back pair. SV is 2 kHz PWM.
  EN, BK and F/R act when low (a V2.0 driver runs with EN low; flip `kBldcRunLevel` for V2.4).
  The driver must stop before F/R changes, so a speed in the other direction holds zero duty
  for `BLDC_REVERSE_DWELL_MS` (1 s) first (`bldc_direction.hpp`). A command timeout cuts the
  duty and drops EN, so the motors coast, which also clears a driver alarm. BK is never used.
  `inverted` in `kDrivetrain` swaps F/R for a mirrored motor.
- **Steering is open loop.** The AS5600 is wired but unused, and there's no homing. The host turns
  the steering by a relative number of stepper pulses. Position counts from wherever the steering
  sat at boot, and there's no software travel limit: the host must keep it inside the mechanical
  travel. Missed steps aren't detected. Moves still ramp with the merceves planner
  (`steering_motion.hpp`, `steering_pulses.hpp`).
- **Protocol**: plain ASCII lines with no framing, checksums or binary packing (see below).

## Calibrate before driving

- `STEPPER_MAX_FREQ_HZ` and `STEPPER_ACCELERATION` in `main.cpp`, and how many pulses the
  steering travel spans (this depends on the DM542T microstep setting).
- `BLDC_REVERSE_DWELL_MS`. (`inverted` is set: BLDC1 is mirrored.)

Also check that positive steps turn right.

## Protocol

One command per line, ended by `\n` (`\r` is ignored), at most 32 characters. Case doesn't matter.

| Host to PC | Meaning |
| --- | --- |
| `D <speed>` | Drivetrain speed `[-1, 1]`, shared by both motors; decimal, no exponent. Send at least every 200 ms, or the drivetrain coasts to a stop. |
| `S <steps>` | Turn steering by this many stepper pulses: positive right, negative left. Relative to where the current move ends, so moves add up. Never resend one. |
| `X` | Stop: the drivetrain coasts, and steering drops the rest of its move and disables the driver. |

Every valid command refreshes the 200 ms timeout. A timeout only stops the drivetrain: steering
finishes the move it was given and holds there. The PC answers a line it can't parse with
`E <line>`.

Every 100 ms the PC sends `T <position> <remaining> <link>`:

- `position`: steering pulses sent since boot, positive right. Counted, not measured.
- `remaining`: pulses left in the current move.
- `link`: `1` while commands are arriving, `0` after a timeout.

Output lines end in `\r\n`. For example, from a serial terminal:

```text
D 0.2
S -400
X
```

## Laptop CLI

`host/igvc_cli.py` stands in for the main controller. It needs Python 3.10+ and pyserial. For the full guide, see
`docs/cli.md`.

```sh
python3 host/igvc_cli.py           # interactive: speed, left, right, steps, go, zero, stop, status, watch
python3 host/igvc_cli.py --watch   # telemetry only, never commands anything
```

While sending, it resends the speed every 50 ms. Steering commands go out once. `stop` and
quitting (or Ctrl-C) send `X`.

## Tests

From `elec/`, `just test-igvc` builds and runs the host tests in `tests/` and the Python protocol
tests in `host/`.
