# Teleop Pi

Keyboard teleoperation client for the RP2040 vehicle controller
(`Andre_Code_For_Thoma`). Speaks the USB CDC protocol described in that
project's README.

## Setup (Raspberry Pi OS)

```sh
sh setup.sh            # venv, requirements, dialout/input groups, unit tests
. .venv/bin/activate
```

If it adds you to a group, log out and back in before using the serial port.

## Flashing the RP2040 from the Pi

Copy the UF2 over (`scp build/andre_rp2040_controller.uf2 cev@<pi>:~/`), then:

```sh
sh flash.sh            # or: sh flash.sh path/to/firmware.uf2
```

It reboots the RP2040 into BOOTSEL over USB, copies the file and waits for it
to restart. Rebooting releases both clutches.

The gamepad bench firmware flashes and flashes back the same way:

```sh
sh flash.sh ~/andre_rp2040_controller_gamepad.uf2   # then swap J11 to the controller
sh flash.sh                                         # J11 back on the Pi: normal firmware
```

It looks for the Pi and a controller in turn, so with the Pi on J11 it comes up
as the usual serial port (and works with `teleop.py`), and with a controller on
J11 the controller drives it. Moving the cable takes up to about 2 s to be
picked up. `deploy_pi.ps1 -Firmware` copies it along with the other UF2s.

## Bench checks

```sh
python3 bench.py record --seconds 60   # per-second sensor/RPM summary, listen-only
python3 bench.py link                  # commands, failsafe request, timeout failsafe
python3 bench.py hold                  # engage clutches, hold steering 6 s
python3 bench.py steer --delta 5       # steer 5 deg left of where it is, then back
```

### Bench-only drive (interlocks off)

To check the throttle output with a multimeter and watch the steering motor
turn before the brake and steering are mechanically complete, copy both UF2s
from the firmware `build/` folder to `~` and run:

```sh
sh bench_drive.sh      # asks you to type BENCH, then starts teleop.py
```

It flashes `andre_rp2040_controller_bench.uf2`: throttle ignores calibration,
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
engaged. The bench
firmware doesn't calibrate the brake, so its brake reads 0% (and
UNCALIBRATED); watch the volts.
The left trigger doesn't move it on the bench, and neither do the keyboard
brake keys. Pushing the right stick past 5% cuts throttle. Teleop starts with
a 10 mph ceiling and 1 mph D-pad steps: arm with Start, raise the limit with
D-pad up, and the right trigger sets PWM duty (GPIO2/3 duty = speed / 10 mph).
The screen shows `BENCH FIRMWARE`. Back/Share/- (or K on the keyboard)
toggles the clutches; the `clutches` line shows what the firmware is driving.
They engage with the first command as usual, and only the bench firmware
accepts the toggle. Quitting (Q, Ctrl+C or an SSH drop)
reflashes the normal firmware. Wheels off the ground, steering and brake
motors uncoupled, e-stop within reach; never drive on it.

Each bench check prints PASS/FAIL lines. `link`, `hold` and `steer` engage the clutches
until the RP2040 is reset, and command the angle the wheel is already at (never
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
python3 telemetry.py          # one readable line per message
python3 telemetry.py --json   # JSON lines, e.g. | tee run.jsonl
python3 telemetry.py --hz     # message rate only
```

The serial port and controller are auto-detected; override with `--port` and
`--gamepad /dev/input/eventN`. Add your user to the `input` group if the
controller isn't found (`sudo usermod -aG input "$USER"`).

## Calibration

```sh
python3 calibrate.py steering    # calibration firmware: limits each side of straight ahead
```

The brake needs no calibration run: when the clutches engage on the first
command, the vehicle firmware takes the rest reading as 0% and 0.42 V
(`BRAKE_FULL_V`) as 100%, then measures its travel by itself: it pushes
until the pressure reaches 0.42 V and releases to 7,000 steps short of that,
the release floor just short of the bite, so braking doesn't cross the free
travel each time. It applies the brake fully once. That takes a few seconds, with the
throttle blocked (teleop shows "brake calibrating"). Keep the pedal at rest
until then.

It prompts for each position, averages the reading once you press Enter
(rejecting it if the reading moved or looks disconnected), checks the set makes
sense, and prints the lines for `src/config.h` and `protocol.py`. Run on the
PC with the firmware source alongside,
`--write ..\teleop_board_firmware\src\config.h` sets them in place. It doesn't
set `STEER_CALIBRATED` or the step sign.

- `steering` needs the calibration firmware
  (`sh flash.sh ~/andre_rp2040_controller_calibrate.uf2`): no throttle, brake
  never driven, and the clutches engage only when the script asks. It runs on
  the keyboard of whatever terminal it's in (not the game controller), so use
  one where you can see the wheels. It releases the clutches (asking first if
  they're engaged); point the wheels straight by hand and press Enter (it
  engages them and records straight ahead); then hold Left/Right (or A/D) to
  jog the motor, tap to nudge, `+`/`-` for speed (up to about 112°/s, capped
  by the firmware), to the furthest point to allow on each side, short of the
  hard stop, and back to straight, pressing Enter at each. The jog has no
  travel limits; watch the wheels. It also says if `STEER_STEP_SIGN` needs
  flipping. Run it again to redo it; no reflash needed. Restore the vehicle
  firmware afterwards with `sh flash.sh` (`teleop.py` and `bench.py` refuse
  to run on the calibration firmware).

Every firmware build takes the wheels as straight ahead when the clutches
engage (the vehicle firmware once per reset, on the first command; the bench
firmware on each engage), so `teleop.py` asks you to point the wheels
straight before its first command whenever the clutches are released.

`teleop.py --monitor` also sends no commands, so the RP2040 never engages its clutches and the
steering wheel and brake pedal can be moved by hand while it shows each raw
sensor voltage. Enter the readings in the CALIBRATION block of the firmware's
`src/config.h`; the firmware README walks through it. Until an axis is marked
calibrated (on the bench firmware, steering also until zeroed) the screen shows `UNCALIBRATED (not driven)` and that stepper never
moves. A latched overtravel or no-progress fault shows as `AXIS FAULT`; reset
the RP2040 to clear it.

## Controller mapping

Names are by position, so this works for Xbox, PlayStation, 8BitDo (X-input
mode) and Switch Pro controllers.

| Control | Action |
| --- | --- |
| Right trigger (RT / R2 / ZR) | Throttle: 0 to the current speed limit. Release to coast |
| Left stick, left/right | Steering angle, proportional; centers when released. Left = +deg |
| Left trigger (LT / L2 / ZL) | Brake, proportional 0–100%. Works even when disarmed; any brake above 5% cuts throttle |
| Start / Options / + | Arm. Only works with the right trigger released |
| Right face button (B / Circle / Nintendo A) | Disarm: speed forced to 0 until re-armed |
| D-pad up / down | Raise / lower speed limit by 1 mph (`--speed-step`; starts at 1 mph, max `--max-speed`) |
| D-pad left / right | Steering trim: each press moves straight ahead 0.5° that way (the wheels follow, and the limits move with it), up to ±10°. Works disarmed. Cleared when the RP2040 resets (bench firmware: also on each clutch engage). Keyboard: [ / ] |
| Back / Share / - | Bench firmware only: toggle the clutches (engaged ↔ released). Keyboard: K |
| Right stick, up/down | Bench firmware only: brake motor speed, open loop. Up = toward applied, down = toward released, centered stops |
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
change the steering target, C centers, [ and ] trim steering left/right, B/V raise/lower brake by 10%, SPACE sets
speed 0 and full brake, Q quits.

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
- The firmware ignores commands whose sequence number isn't newer than the last
  one it accepted, and remembers that across client restarts. The client detects
  this from the telemetry "command active" bit and jumps its sequence forward
  (shown as `seq resyncs`), recovering within about 3 s.

## Tests

```sh
python3 -m unittest -v test_protocol test_controls test_telemetry test_bench test_calibrate
```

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
They use the UF2s in `..\teleop_board_firmware\build\` by default:

```powershell
.\flash.ps1                 # or: .\flash.ps1 -Uf2 path\to\firmware.uf2
.\bench_drive.ps1           # type BENCH; reflashes the normal firmware on quit
```

Quit `bench_drive.ps1` with Q or Ctrl+C; closing the window skips the restore,
so run `.\flash.ps1` afterwards if that happens.
