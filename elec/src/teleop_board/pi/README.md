# Teleop Pi

Keyboard and gamepad teleoperation client for the teleop board, the RP2040
vehicle controller whose firmware is the folder above this one
(`elec/src/teleop_board`). Speaks its USB CDC protocol, version 6 (see
[Protocol](#protocol)).

## Setup (Raspberry Pi OS, or a Jetson)

```sh
sh setup.sh            # venv, requirements, dialout/input groups, unit tests
. .venv/bin/activate
```

If it adds you to a group, log out and back in before using the serial port.

The scripts are plain Python 3 with pyserial (plus evdev for a controller on
Linux), with nothing specific to the Raspberry Pi, so they run the same on an
NVIDIA Jetson or any other Linux machine: the RP2040 shows up as
`/dev/ttyACM*` (and
`/dev/serial/by-id/usb-Raspberry_Pi_CEV_Teleop_Board_<serial>-if00`) and is
found by its USB product name, "CEV Teleop Board". The merceves board on the
same car has the same vendor ID (0x2E8A) but calls itself "Pico", and is never
picked. If no port has the teleop name (Windows doesn't report names), the
scripts take the only unnamed 0x2E8A port, and if there are several they stop
and ask for `--port`. On Ubuntu-based images
(Jetson Linux) install `python3-venv` first if `setup.sh` can't create the
venv, and if ModemManager is running, stop it or tell it to ignore the RP2040
(it probes new `/dev/ttyACM*` ports, and the port reappears on every mode
switch).

## Firmware and modes

There is one firmware, `teleop_board.uf2`, built to
`elec/build/src/teleop_board/teleop_board.uf2`. It has three run-time modes:

| Mode | What it does |
| --- | --- |
| `vehicle` | Every safety check on. The only mode to drive in; `teleop.py` and `bench.py` use it |
| `bench` | Bench checks only: throttle interlocks off, steering and brake open loop (see [Bench-only drive](#bench-only-drive-interlocks-off)) |
| `calibrate` | For `calibrate.py`: no throttle, brake held, steering jog, clutches only when asked |

The board always starts in vehicle mode: at power-up, after a crash or
watchdog reset, and after flashing. Switching reboots the RP2040 into the new
mode, which releases both clutches; its serial port drops and comes back
within a few seconds (usually as the same `/dev/ttyACM*`). The firmware
refuses to switch while the vehicle may be moving: a wheel above 5 rpm, or
throttle on within the last 3 s; and in vehicle mode also while the brake is
applied (measured or target above 5%), since the reboot releases it and a car
held on a slope would roll.

Bench and calibrate modes fall back to vehicle mode on their own after 30 s
with no host holding the serial port open (DTR) and no gamepad on J11, once
the vehicle is stopped. A short gap between scripts (`bench_drive.sh` runs
`mode.py`, then `teleop.py`) is fine, but leaving the Pi unplugged returns
the board to vehicle mode.

```sh
python3 mode.py                # print the current mode
python3 mode.py bench          # or vehicle, calibrate; --port, --timeout
```

`mode.py` keeps asking for 10 s (`--timeout`), then says whether the board
refused (a wheel turning, throttle on, the brake applied, or, with none of
those in telemetry, the vehicle may be moving) or stopped answering. `bench_drive.sh`
and `calibrate.py` switch modes themselves and switch back to vehicle mode
when they end, Ctrl+C included; `bench.py` switches to vehicle mode if
needed. Telemetry reports the mode (byte 46), and `teleop.py` and
`telemetry.py` show it. If a switch back fails, run `python3 mode.py
vehicle` or power-cycle the board.

### Flashing the RP2040 from the Pi

Copy the UF2 to the Pi's home directory (`deploy_pi.ps1 -Firmware`, or
`scp elec/build/src/teleop_board/teleop_board.uf2 cev@<pi>:~/`), then:

```sh
sh flash.sh            # ~/teleop_board.uf2; or: sh flash.sh path/to/teleop_board.uf2
```

It reboots the RP2040 into BOOTSEL over USB, copies the file and waits for it
to restart, in vehicle mode. Rebooting releases both clutches. Run from the
monorepo with no `~/teleop_board.uf2`, it flashes the build in
`elec/build/src/teleop_board/`.

### A gamepad straight on the board (no Pi)

The RP2040's USB port, J11, takes either a host (the Pi or a Jetson, as a
serial port) or a wired DualShock 4 / DualSense controller, and tells them
apart by itself; moving the cable takes a moment to be picked up. With a
controller on J11 the board drives itself the way `teleop.py` does in the
mode it's in:

- Vehicle mode: closed-loop steering from the left stick, right trigger speed
  up to the speed limit (D-pad up/down, starting at 1 mph), left trigger
  brake, D-pad left/right steering trim, Options arms, Circle disarms.
- Bench mode: the bench mapping below (right stick = brake motor rate, Share
  toggles the clutches), with the same bench precautions.
- Holding Circle + Triangle for 3 s while disarmed switches vehicle <-> bench
  (calibrate -> vehicle). Three short buzzes mean the board refused: the car
  may be moving, or the brake is applied.
- The pad only arms in bench mode if it switched the board into bench mode
  itself (Circle + Triangle). If a host put the board in bench mode, the pad
  won't arm there.
- Unplugging the pad in bench (or calibrate) mode with no host on the port
  returns the board to vehicle mode after 30 s.
- Lightbar: red armed; disarmed, blue in vehicle mode, amber in bench mode,
  green in calibrate mode.

## Bench checks

```sh
python3 bench.py record --seconds 60   # per-second sensor/RPM summary, listen-only
python3 bench.py link                  # commands, failsafe request, timeout failsafe
python3 bench.py hold                  # engage clutches, hold steering 6 s
python3 bench.py steer --delta-v 0.034 # steer 0.034 V left of where it is, then back
```

`link`, `hold` and `steer` need vehicle mode (closed-loop steering) and
switch the board to it first if it's in bench or calibrate mode.
Steering positions are in steering sensor volts from straight ahead, + =
left, as on the wire (see [Steering units](#steering-units)): `steer`
defaults to 0.034 V and checks within 0.010 V.

### Bench-only drive (interlocks off)

To check the throttle output with a multimeter and watch the steering motor
turn before the brake and steering are mechanically complete, run:

```sh
sh bench_drive.sh      # asks you to type BENCH, then starts teleop.py in bench mode
```

It switches the board to bench mode: throttle ignores calibration,
sensor and fault interlocks (brake above 5% and the comms timeout still cut
it), and the steering motor runs open loop: stick deflection sets its speed and
direction, up to `BENCH_STEER_MAX_STEPS_PER_S` (2000 steps/s, set in the
firmware's `config.h`) at full stick; centered stops it. No travel limits. The
brake motor works the same way from the right stick: push up to step toward
applied, pull down toward released, up to `BENCH_BRAKE_MAX_STEPS_PER_S`
(2000 steps/s); centered, or commands stopping, stops it (no failsafe ramp).
Once the brake sensor reads 0.1 V above where it sat while the clutches were
released, it also stops pushing if the pressure stops rising (the firmware's
high-watermark filter; the brake line shows `AT LIMIT`), and it never pushes
more than 30,000 motor steps (`BRAKE_PUSH_MAX_STEPS`) past where the clutches
engaged. Bench mode doesn't calibrate the brake, so its brake reads 0% (and
UNCALIBRATED); watch the volts.
The left trigger doesn't move it on the bench, and neither do the keyboard
brake keys. Pushing the right stick past 5% cuts throttle. Teleop starts with
a 10 mph ceiling and 1 mph D-pad steps: arm with Start, raise the limit with
D-pad up, and the right trigger sets PWM duty (GPIO2/3 duty = speed / 10 mph).
The screen shows `BENCH MODE`. Back/Share/- (or K on the keyboard)
toggles the clutches; the `clutches` line shows what the firmware is driving.
They engage with the first command as usual, and only bench mode
accepts the toggle. Quitting (Q, Ctrl+C or an SSH drop) switches back to
vehicle mode (logged to `~/bench_drive_restore.log`; it waits out the
firmware's 3 s refusal after throttle). Wheels off the ground, steering and
brake motors uncoupled, e-stop within reach; never drive on it.

Each bench check prints PASS/FAIL lines. `link`, `hold` and `steer` engage the clutches
until the RP2040 is reset (or switches mode), and command the position the wheel is already at (never
0), so a calibrated steering axis never swings to center on its own. `steer`
asks for confirmation; `--yes` skips it.

## Run

```sh
python3 teleop.py --monitor          # telemetry only, sends nothing (clutches stay released)
python3 teleop.py --probe-gamepad    # print raw controller events to check mapping
python3 teleop.py                    # drive with the controller
python3 teleop.py --input keyboard   # drive with the keyboard instead
```

The throttle does nothing until you arm: release the right trigger and press
Start/Options (B/Circle disarms). The speed limit starts at 1 mph (or
`--max-speed`, if lower) and D-pad up raises it to `--max-speed`. The
`throttle` line on the screen shows the trigger, the speed being sent, and,
when it's held at 0, why: disarmed, the brake, a lost link, or (from
telemetry) the firmware's interlocks such as an uncalibrated axis, a sensor
fault or a latched fault.

To watch telemetry live over SSH (listen-only, like `ros2 topic echo`; don't
run it alongside `teleop.py`):

```sh
python3 telemetry.py          # one readable line per message (20 Hz)
python3 telemetry.py --json   # JSON lines in the wire's SI units, e.g. | tee run.jsonl
python3 telemetry.py --hz     # message rate only
```

The serial port and controller are auto-detected; override with `--port` and
`--gamepad /dev/input/eventN`. Add your user to the `input` group if the
controller isn't found (`sudo usermod -aG input "$USER"`).

## Calibration

```sh
python3 calibrate.py steering    # calibrate mode: limits each side of straight ahead
```

The brake needs no calibration run: when the clutches engage on the first
command, the firmware (in vehicle mode) takes the rest reading as 0% and 0.42 V
(`BRAKE_FULL_V`) as 100%, then measures its travel by itself: it pushes
until the pressure reaches 0.42 V and releases to 7,000 steps short of that,
the release floor just short of the bite, so braking doesn't cross the free
travel each time. It applies the brake fully once. That takes a few seconds, with the
throttle blocked (teleop shows "brake calibrating"). Keep the pedal at rest
until then.

It prompts for each position, averages the reading once you press Enter
(rejecting it if the reading moved or looks disconnected), checks the set makes
sense, and prints the lines for `src/config.h` and `protocol.py`. Run from
this folder in the monorepo, `--write ../src/config.h` sets them in place
(and in this folder's `protocol.py`). It doesn't set `STEER_CALIBRATED` or
the step sign.

- `steering` switches the board to calibrate mode (no throttle, brake
  never driven, and the clutches engage only when the script asks) and back
  to vehicle mode when it ends, Ctrl+C included; the vehicle must be stopped
  for both switches. It runs on
  the keyboard of whatever terminal it's in (not the game controller), so use
  one where you can see the wheels. It releases the clutches (asking first if
  they're engaged); point the wheels straight by hand and press Enter (it
  engages them and records straight ahead); then hold Left/Right (or A/D) to
  jog the motor, tap to nudge, `+`/`-` for speed (up to the firmware's
  500 steps/s, about 0.19 V/s at the sensor), to the furthest point to allow on each side, short of the
  hard stop, and back to straight, pressing Enter at each. The jog has no
  travel limits; watch the wheels. It shows positions in sensor volts from
  straight ahead and also says if `STEER_STEP_SIGN` needs
  flipping. Run it again to redo it. If it couldn't switch back, run
  `python3 mode.py vehicle` or power-cycle the board (`teleop.py` refuses to
  drive in calibrate mode, and `bench.py` switches to vehicle mode itself).

Every mode takes the wheels as straight ahead when the clutches
engage (vehicle mode once per reset, on the first command; bench mode on
each engage), so `teleop.py` asks you to point the wheels
straight before its first command whenever the clutches are released.

`teleop.py --monitor` also sends no commands, so the RP2040 never engages its clutches and the
steering wheel and brake pedal can be moved by hand while it shows each raw
sensor voltage. Enter the readings in the CALIBRATION block of the firmware's
`src/config.h`; the firmware README walks through it. Until an axis is marked
calibrated (in bench mode, steering also until zeroed) the screen shows `UNCALIBRATED (not driven)` and that stepper never
moves. A latched overtravel or no-progress fault shows as `AXIS FAULT`; reset
the RP2040 to clear it.

## Controller mapping

Names are by position, so this works for Xbox, PlayStation, 8BitDo (X-input
mode) and Switch Pro controllers.

| Control | Action |
| --- | --- |
| Right trigger (RT / R2 / ZR) | Throttle: 0 to the current speed limit. Release to coast |
| Left stick, left/right | Steering, proportional, up to ±0.7 V from straight ahead (`--max-steer-v`); centers when released. Left = + |
| Left trigger (LT / L2 / ZL) | Brake, proportional 0–100%. Works even when disarmed; any brake above 5% cuts throttle |
| Start / Options / + | Arm. Only works with the right trigger released |
| Right face button (B / Circle / Nintendo A) | Disarm: speed forced to 0 until re-armed |
| D-pad up / down | Raise / lower speed limit by 1 mph (`--speed-step`; starts at 1 mph, max `--max-speed`) |
| D-pad left / right | Steering trim: each press moves straight ahead 0.0035 V that way (the wheels follow, and the limits move with it), up to ±0.067 V. Works disarmed. Cleared when the RP2040 resets (bench mode: also on each clutch engage). Keyboard: [ / ] |
| Back / Share / - | Bench mode only: toggle the clutches (engaged ↔ released). Keyboard: K |
| Right stick, up/down | Bench mode only: brake motor speed, open loop. Up = toward applied, down = toward released, centered stops |
| Keyboard SPACE / Q | Disarm / quit |

Use `--invert-steering` if the wheels turn the wrong way. The client starts disarmed. It disarms automatically if the controller
disconnects or telemetry is lost for 1 s. Controllers whose ABS_Z/ABS_RZ axes
rest mid-range (a second stick, not triggers) are refused so a stick can't
command throttle.

If the controller disconnects, the client disarms and sends the firmware failsafe
requests instead of commands. The firmware then does exactly what it does when
comms drop: cuts throttle, holds steering, and ramps the brake to 100% over 1 s.
When the controller reconnects, normal commands resume (re-arm with Start). With
no controller connected at startup, this applies the brake right away.

Keyboard mode: Up/W and Down/S change the target speed, Left/A and Right/D
change the steering target by 0.013 V (`--steer-step-v`), C centers, [ and ] trim steering left/right, B/V raise/lower brake by 10%, SPACE sets
speed 0 and full brake, Q quits.

## Steering units

Steering is in volts of the steering sensor away from its straight-ahead
reading, + = a left turn, everywhere on the Pi side and on the wire: the
DRIVE target, the trim step and the measured steering in telemetry. Straight
ahead is the reading when the clutches engaged; the travel is ±0.7 V of it
(`STEER_LIMIT_V`). These are not road-wheel degrees. The firmware's
`config.h` still has `STEER_SENSOR_V_PER_DEG` (-0.006715 V per "degree"),
which `calibrate.py` prints and `--write`s, but nothing on the wire uses it.
For the old numbers: 1 old "degree" = 0.006715 V, so the old 0.5° trim step
is 0.0035 V and 5° is 0.034 V.

`teleop.py --max-steer-v` sets the steering at full stick (default 0.7, the
whole window), `--steer-step-v` the keyboard step (default 0.013 V).

## Safety behavior

- Commands stream at 20 Hz (`--rate`). If none arrive for 500 ms the firmware
  cuts throttle, holds steering, keeps both clutches engaged and ramps the brake
  to 100% over 1 s. That includes quitting this program.
- Quitting sends zero-speed commands before closing the port.
- Speed is capped at 10 mph by default (`--max-speed`, which is also the firmware cap).
- If telemetry stops for 1 s the speed target is forced to 0 and must be raised
  again after the link recovers.
- Keep a hardware e-stop within reach: an RP2040 reset or loss of its power
  releases both clutches, and with them the brake.

## Notes

- The port is opened at 115200 with DTR asserted. Never open it at 1200 baud:
  that reboots the RP2040 into BOOTSEL.
- Firmware older than protocol version 6 isn't understood: its frames show up
  as `bad` or `ignored` in teleop's counters and no telemetry arrives
  (`telemetry.py` says so while waiting). Reflash it.
  That includes the four separate UF2s from before modes (version 4).

## Protocol

Version 6, the same framing as the merceves board. Each frame is
COBS-encoded and ends in one `0x00` byte; decoded it is `[type u8][payload]`.
Multi-byte values are little-endian and floats are IEEE-754 `f32`. There is
no checksum, sequence number or header: USB checks every packet, and each type
has a fixed payload length, so a frame of any other length is ignored. A run
longer than the longest frame (51 bytes with its `0x00`) or one that doesn't
decode is dropped. Example: type `0x01` with `f32` -0.5, `f32` 0.25 encodes to
`02 01 01 01 02 bf 01 03 80 3e 00`.

Pi to board:

| Type | Name | Payload |
| --- | --- | --- |
| `0x01` | DRIVE | 12 bytes: `f32` steering target, volts of the steering sensor away from its straight-ahead reading, + = left turn, clamped by the firmware to ±0.7 V (`STEER_LIMIT_V`; in bench and calibrate modes, open-loop steering, the step rate scales with value / 0.7 V); `f32` speed, m/s, ≥ 0 (no reverse); `f32` brake, fraction 0..1 of full (bench mode: signed -1..1 open-loop motor rate, negative toward released). Non-finite values make the firmware drop the frame |
| `0x03` | FAILSAFE | 1 byte: `u8` reason, 1 = operator controller lost. Same braking as a timeout, but keeps the link alive |
| `0x04` | CLUTCH | 1 byte: `u8` 0 release, 1 engage. Bench and calibrate modes only; doesn't keep the link alive |
| `0x05` | STEER_TRIM | 4 bytes: `f32` step in volts, + = left, applied once; the total is capped at ±0.067 V. Doesn't keep the link alive |
| `0x06` | MODE | 1 byte: `u8` mode, 0 vehicle, 1 bench, 2 calibrate. The board reboots into it at once (the serial port drops and comes back). Ignored, with no reply, if the mode is invalid or already running, the vehicle may be moving (a wheel above 5 rpm, throttle within 3 s), or in vehicle mode the brake is applied (measured or target above 5%). Neither engages the clutches nor keeps the link alive; `link.set_mode()` sends it and waits for telemetry in the new mode |

Any DRIVE or FAILSAFE keeps the link alive; after 500 ms without one the
firmware goes to failsafe. The scripts work in mph and percent and convert at
`protocol.encode_command()`; steering stays in volts.

Board to Pi: TELEMETRY (`0x02`) at 20 Hz, 48 bytes. Offsets are within the
payload, after the type byte:

| Offset | Type | Field |
| --- | --- | --- |
| 0 | `f32` | measured steering, volts away from straight ahead, + = left (unclamped) |
| 4 | `f32` | measured brake, fraction 0..1 of full (can read slightly below 0) |
| 8, 12, 16, 20 | `f32` | wheel speed, rot/s: front left, front right, back right, back left (magnitudes) |
| 24 | `f32` | vehicle speed, m/s (rear-wheel average) |
| 28 | `f32` | throttle PWM duty, fraction 0..1 |
| 32 | `u16` | status bits (`STATUS_*` in `protocol.py`) |
| 34 | `f32` | steering sensor, raw volts (absolute reading) |
| 38 | `f32` | brake sensor, volts |
| 42 | `i32` | brake motor steps past where the clutches engaged (+ = applying) |
| 46 | `u8` | mode: 0 vehicle, 1 bench, 2 calibrate (status bit `0x4000` is also set in bench mode) |
| 47 | `u8` | protocol version (6) |

The screens show the steering in volts from straight ahead (e.g. `+0.123 V`),
the brake and throttle in %, the speed in mph and the
wheels in rpm; `telemetry.py --json` and the telemetry in `teleop.py --log` keep the wire's
units.

## Tests

```sh
python3 -m unittest -v
```

Tests that import `link.py` skip without pyserial. `test_mode` switches modes
against a fake board whose serial port drops and comes back. `test_calibrate` also
checks `--write` against `../src/config.h` when the firmware is alongside.

## Running on Windows

Everything above also runs on a Windows PC with the RP2040 plugged in over
USB; the port (e.g. `COM4`) is auto-detected. One-time setup in PowerShell:

```powershell
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt   # adds windows-curses
```

Then use `.\.venv\Scripts\python.exe` in place of `python3`, e.g.
`.\.venv\Scripts\python.exe teleop.py`. The controller is read through XInput
(`gamepad_windows.py`): Xbox controllers and pads in X-input mode work as-is;
PlayStation and Switch Pro controllers need Steam Input or DS4Windows.
`--gamepad` takes an XInput slot (0-3) instead of a device path.

The shell scripts have PowerShell versions (run with
`powershell -ExecutionPolicy Bypass -File <script>` if scripts are blocked).
`flash.ps1` uses the UF2 in the monorepo's `elec\build\src\teleop_board\` by
default:

```powershell
.\flash.ps1                 # or: .\flash.ps1 -Uf2 path\to\teleop_board.uf2
.\bench_drive.ps1           # type BENCH; switches back to vehicle mode on quit
.\.venv\Scripts\python.exe mode.py bench   # or vehicle, calibrate
```

Quit `bench_drive.ps1` with Q or Ctrl+C; closing the window skips the switch
back, so run `mode.py vehicle` (or power-cycle the board) if that happens.
