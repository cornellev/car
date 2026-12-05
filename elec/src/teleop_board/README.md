# teleop_board

RP2040 firmware for the teleop board: steering and brake steppers, clutches, throttle, and wheel speed and position sensors, driven over USB by the Pi (`pi/`), the Zenoh node (`auto/teleop_board`, e.g. on the Jetson), or a gamepad plugged straight into it. One firmware covers all three: it works out what is plugged in and which mode to run in. The board's hardware and schematics live in the Teleoperation_V1.1 Altium project.

## Build

Set up `elec/` as in [elec/README.md](../../README.md), then from `elec/`:

```sh
just build                               # every board, this one included
just build-target teleop_board           # just this one
just flash teleop_board                  # build and flash over USB (picotool)
```

The UF2 is at `build/src/teleop_board/teleop_board.uf2` under `elec/`. To flash by hand, hold BOOTSEL while connecting the board, then copy the UF2 to the mounted RP2040 drive. From the Pi, use `pi/flash.sh` (see `pi/README.md`). Nothing flashes it automatically: the Zenoh node only talks to it, and warns if it hears no telemetry of this protocol.

The firmware is C, not C++ like the other boards, and needs TinyUSB in both roles, so `CMakeLists.txt` defines it itself instead of using `add_board()`. It keeps `add_board()`'s rules: `-Wall -Wextra`, USB stdio, and no heap. Its USB product name is "CEV Teleop Board" (manufacturer "Raspberry Pi", the SDK's IDs), so hosts can tell it from the merceves Pico; on Linux it appears as `/dev/serial/by-id/usb-Raspberry_Pi_CEV_Teleop_Board_<serial>-if00`.

### Modes

The mode (`src/mode.h`) is fixed from boot to the next reset, and every power-up, crash, watchdog reset and flash starts in **vehicle** mode. A host switches it with a mode message (`0x06`, below), which the board accepts only while stopped and not held by the brake (no wheel above `FAILSAFE_MOVING_RPM`, no throttle within `FAILSAFE_THROTTLE_RECENT_US`, brake measured and target at most 5%, `MODE_SWITCH_MAX_BRAKE_PERCENT`; the reboot releases the clutches and with them the brake, so a car held on a slope would roll): it then reboots straight into the new mode, so the USB port drops and comes back after a second or two, and each mode starts as cleanly as the separate builds it replaces did. Telemetry byte 46 reports the mode. On the Pi, `bench.py`, `bench_drive.sh` and `calibrate.py` switch modes themselves and switch back on exit, and `pi/mode.py` switches by hand. Bench and calibration modes go back to vehicle mode by themselves once nothing has used them for 30 s (`MODE_REVERT_US`: no host holding the serial port open, no pad) and a switch is allowed, so a bench tool that died or a Pi that was unplugged doesn't leave the interlocks off. The Zenoh node drives only in vehicle mode: in any other it sends nothing and asks for vehicle mode until the board takes it (see `auto/teleop_board/src/main.rs` for its other rules).

- **Vehicle** (`0`): every safety check on. The only mode to drive in.
- **Bench** (`1`), for bench checks only: throttle follows the command with only the brake interlock and the comms timeout left (no calibration, sensor or fault interlocks, and no speed PID), and steering runs open loop: the commanded angle sets the step rate, from 0 at center to `BENCH_STEER_MAX_STEPS_PER_S` (2000 steps/s; it may exceed `STEPPER_MAX_HZ`) at full travel, with no sensor feedback or travel limits. The brake runs open loop the same way: the drive command's brake field is read as a signed fraction (-1 to 1) and sets the step rate up to `BENCH_BRAKE_MAX_STEPS_PER_S`, positive toward applied, negative toward released; when commands stop it stops instead of ramping to the failsafe level. The brake high-watermark filter (below) still applies. Steering is zeroed on each clutch engage, as before; that only sets the reported angle. Telemetry status bit 14 is set. Use it only with the drive wheels off the ground and the steering motor uncoupled; never drive in it.
- **Calibration** (`2`), for the Pi's `calibrate.py steering` only: throttle is always off, the brake is never driven (and doesn't ramp on a timeout), the clutches engage only when a clutch message asks (commands alone don't), and steering runs open loop like bench mode but capped at `CALIBRATE_STEER_MAX_STEPS_PER_S` (500 steps/s at full command, about 0.19 V/s of the steering sensor). Never drive in it.

### What's plugged into J11: host or gamepad

The RP2040's USB-C port (J11) serves whichever is plugged in: a host (the Pi or the Jetson, as a USB serial device) or a wired gamepad (the board as a USB host, TinyUSB, `src/gamepad.c`).

- **Attach pause:** TinyUSB's host stack busy-waits about 0.5 s while a pad enumerates. The firmware overrides that wait (`tusb_time_delay_ms_api` in `main.c`) to keep the control loop running meanwhile, so the steppers and throttle stay under its limits and the link timeout.
- **Port detection** (`src/usb_port.c`): an idle host port and the Pi look the same on the wire, so J11 takes turns: a USB device for 1.5 s (`USB_PORT_DEVICE_WINDOW_US`) waiting for a host to enumerate it, then a host for 0.5 s (`USB_PORT_HOST_WINDOW_US`) waiting for a device to attach. Whichever answers keeps the port until it's been gone for a window, so swapping the cable takes up to about 2 s to be picked up.
- **With a host:** the CDC link below, with the 1200-baud reset into BOOTSEL that `flash.sh` and picotool use.
- **With a gamepad:** `src/gamepad_control.c` maps the pad the way `teleop.py` does, for the current mode, and hands the messages straight to the vehicle code, so every check of that mode applies. It can take over from a host without a reboot.

- **Controllers:** wired Sony DualShock 4 (CUH-ZCT1/ZCT2) or DualSense / DualSense Edge. Other pads are ignored. Bluetooth isn't possible (the board has no radio).
- **Controls, vehicle mode:** left stick steering (closed loop, across the whole window, `GAMEPAD_MAX_STEER_V`), right trigger speed × speed limit, left trigger brake, D-pad left/right steering trim (`GAMEPAD_STEER_TRIM_STEP_V` per press), D-pad up/down speed limit (starts at 1 mph, 1 mph steps, up to `SPEED_COMMAND_MAX_MPH`), Options arms (only with the throttle released), Circle held disarms. The brake works armed or not; above 5% it cuts throttle. The pad starts disarmed whenever it (re)connects.
- **Controls, bench mode:** as above, but steering is the open-loop rate, the right stick drives the brake motor (up toward applied) instead of the left trigger, and Share/Create toggles the clutches. Either trigger or the right stick above 5% cuts throttle.
- **Switching mode:** hold Circle + Triangle for 3 s (`GAMEPAD_MODE_HOLD_US`) while disarmed: vehicle goes to bench, bench or calibration to vehicle. The board reboots, and the pad reconnects a couple of seconds later. If the car may be moving or the brake is holding it, it refuses, with three short buzzes. In bench or calibration mode the pad only arms if it asked for that mode itself; if a host put the board there, Options gives three buzzes instead.
- **Feedback, with no screen:** the board LED is off with no controller (including while the Pi has the port), on with one connected, and blinks while armed. The lightbar is red when armed; disarmed, it shows the mode: blue vehicle, amber bench, green calibration. Rumble gives the `teleop.py` ready/arm/disarm cues plus a short tick for each speed-limit step.
- **Controller lost** (unplugged, or no report for `GAMEPAD_REPORT_TIMEOUT_US`): failsafe messages, so throttle goes to zero and both axes hold. Re-arm after it reconnects. Nothing is sent before the first connect, so the clutches stay released until then.
- **VBUS:** J11's VBUS only feeds the board's 3.3 V regulator (U4). Nothing on the board drives it, so the board can't power the controller by itself. Feed 5 V into the cable: a USB-C OTG adapter with power pass-through (controller on its USB-A side, power port from J7 or any 5 V supply) works with no board changes. Don't jumper +5 V onto J11's VBUS unless that port will never be plugged into a computer or the Pi again; the board's 5 V would then fight theirs.

## USB CDC Protocol

The framing is the same as the merceves board's (`elec/src/merceves`): each frame is [COBS](https://en.wikipedia.org/wiki/Consistent_Overhead_Byte_Stuffing)-encoded and ends in one `0x00` byte, so a dropped byte loses only that frame. Decoded, a frame is `[type u8][payload]`. Multi-byte values are little-endian, floats are IEEE-754 `f32`, and units are SI, except steering, which is in steering-sensor volts from straight ahead (+ = left): the firmware never knew the road-wheel angle, so hosts convert with a measured ratio. There is no checksum: USB CRC-checks every packet and resends bad ones, and every type has a fixed length, so a frame that lost or gained bytes is dropped. The code is `src/protocol.c`, with a host test in `tests/protocol_test.c`:

```sh
cc -std=c11 -Wall -Wextra -Werror -Isrc tests/protocol_test.c src/protocol.c -o /tmp/protocol_test && /tmp/protocol_test
```

The same messages are decoded by `pi/protocol.py` and by the Zenoh node in `auto/teleop_board`. Protocol version 6: version 4 plus modes (the mode message, and byte 46 as the mode instead of the build; that was 5) and steering in sensor volts instead of the firmware's internal degrees (6), so hosts can tell this firmware from earlier ones. Version 3 (an `A5 5A` header, sequence numbers, CRC-32 and fixed-point fields) is gone.

Host to board:

| Type | Name | Payload |
| ---: | --- | --- |
| `0x01` | Drive | `f32` steering, sensor volts from straight ahead, + = left (clamped to ±`STEER_LIMIT_V`, 0.7 V); `f32` speed, m/s (no reverse: below 0 reads as 0); `f32` brake, 0 released to 1 fully applied (`BRAKE_FULL_V`); bench mode reads it as a signed open-loop rate, -1 to 1. 12 bytes |
| `0x03` | Failsafe request | `u8` reason: `1` operator controller lost (Pi), `2` control commands stale (Zenoh node). The firmware treats every reason the same. 1 byte |
| `0x04` | Clutch | `u8` `0` release, `1` engage. Bench and calibration modes only (vehicle mode ignores it). 1 byte |
| `0x05` | Steering trim | `f32` step, sensor volts, + = left. 4 bytes |
| `0x06` | Mode | `u8` `0` vehicle, `1` bench, `2` calibration. Ignored unless the car is stopped with the brake released, the mode is valid and differs from the current one; otherwise the board reboots into it at once (see Modes). Not a command: it neither engages the clutches nor keeps the link alive. 1 byte |

A drive command with a non-finite field is dropped whole. Steering and speed are clamped to the calibrated travel and `SPEED_COMMAND_MAX_MPH`. A clutch message applies once a command has been received and doesn't keep the link alive. In bench mode the first command engages the clutches and this can release them; in calibration mode they engage only when this asks. Each steering trim message moves steering 0° (and the travel limits with it) by its step, once, so the wheels follow it. The total is capped at ±0.067 V (`STEER_TRIM_MAX_DEG` × `STEER_SENSOR_V_PER_DEG`, 10 × 0.006715 V) and cleared on reset (bench and calibration modes: whenever steering is zeroed, each clutch engage; before zeroing it is ignored). It doesn't keep the link alive.

Send a drive or failsafe message periodically; the link expires 500 ms after the last one. Both clutches are released at power-up and engage on the first valid drive or failsafe message; after that they stay engaged until reset. The firmware enters **failsafe** when the link expires or while the host sends failsafe requests: throttle ramps to zero (`SPEED_ACCEL_MAX_MPH_PER_S`) and steering holds its position. If the vehicle may be moving (a wheel above `FAILSAFE_MOVING_RPM`, or throttle on within `FAILSAFE_THROTTLE_RECENT_US`), the brake target ramps from its current value to 100% over 1 s (`BRAKE_FAILSAFE_PERCENT`, `BRAKE_FAILSAFE_RAMP_US`) and status bit 5 (failsafe braking) is set; otherwise the brake stays at its last commanded level until a wheel starts turning. Normal control resumes with the next command. A brake target above 5% forces throttle to zero.

Board to host: telemetry (type `0x02`) at 20 Hz (`TELEMETRY_HZ`), 48 bytes. Offsets are into the payload, after the type byte:

| Offset | Type | Field |
| ---: | --- | --- |
| 0 | `f32` | Steering, sensor volts from straight ahead, + = left, unclamped (offset 34 is the raw reading) |
| 4 | `f32` | Measured brake, 0 released to 1 fully applied (can read slightly below 0) |
| 8 | `f32` | Front-left wheel, rot/s |
| 12 | `f32` | Front-right wheel, rot/s |
| 16 | `f32` | Back-right wheel, rot/s |
| 20 | `f32` | Back-left wheel, rot/s |
| 24 | `f32` | Speed, m/s: the average of the back wheels |
| 28 | `f32` | Throttle duty, 0 to 1 |
| 32 | `u16` | Status bitfield (below) |
| 34 | `f32` | Steering sensor, volts |
| 38 | `f32` | Brake sensor, volts |
| 42 | `i32` | Brake motor steps past where the clutches engaged, + = applying |
| 46 | `u8` | Mode (`src/mode.h`): `0` vehicle, `1` bench, `2` calibration |
| 47 | `u8` | Protocol version, `6` |

The wheel sensors don't sense direction, so wheel speeds and speed are never negative. If the host isn't reading, telemetry is dropped after 1 ms (`PICO_STDIO_USB_STDOUT_TIMEOUT_US`) instead of stalling the control loop.

| Status bit | Meaning |
| ---: | --- |
| 0 | Command active |
| 1 | Steering sensor reading valid (not near 0 V or 3.3 V, which indicates a disconnected or shorted sensor; throttle is blocked while clear) |
| 2 | Brake sensor reading valid (same rule; throttle is blocked while clear) |
| 3 | Steering at or past its calibrated travel |
| 4 | Brake at or past 0% or 100%, or stopped by the high-watermark filter |
| 5 | Failsafe braking (commands timed out) |
| 6 | Steering overtravel fault (latched) |
| 7 | Steering no-progress fault (latched) |
| 8 | Brake overtravel fault (latched) |
| 9 | Brake no-progress fault (latched) |
| 10 | Steering uncalibrated (`STEER_CALIBRATED` is 0), or (bench and calibration modes) not yet zeroed since the clutches engaged; never stepped, and throttle is blocked |
| 11 | Brake uncalibrated: in vehicle mode, before the first command or after the brake scale failed (throttle is blocked); always set in bench and calibration modes |
| 12 | Host link active (a valid command or failsafe request within 500 ms) |
| 13 | Failsafe requested by the host (latest message was type 3) |
| 14 | Bench mode: throttle interlocks off, steering and brake open loop, clutch messages honored |
| 15 | Clutches engaged (outputs driven to engage) |

## Hardware Defaults To Verify

The values in `src/config.h` are starting assumptions, not calibrated vehicle parameters (see Calibration below). Confirm ADC wiring and sensor pin voltages, encoder pulses per revolution, steering travel and polarity, motor step angle and DM542T microstep switches, enable-input polarity, and the filtered throttle input range before enabling the mechanism. RP2040 ADC pins must never exceed 3.3 V. GPIO2 and GPIO3 output the same 25 kHz PWM duty for the RC-filtered, forward-only speed input.

The DM542T inputs are wired common-anode: PUL+, DIR+, and ENA+ connect to +5 V, and GPIO10–15 drive PUL-, DIR-, and ENA- through U7, a non-inverting SN74AHCT244 buffer powered from +5 V, so each optocoupler conducts while its GPIO is low (`STEPPER_INPUTS_COMMON_ANODE` in `src/config.h`). Set each DM542T's logic-level switch (S2 on drivers that have one) to 5 V. PUL idles high and steps on the low half of each period; ENA- is driven high to enable a driver and low to disable it. Both drivers are enabled whenever the firmware runs, so the motors hold position when not stepping. While the RP2040 is in reset or BOOTSEL its pins are pulled low, so the buffer drives every input on and both drivers are disabled (no holding torque, like the released clutches). Reversing the DIR polarity flips the steering direction; verify it before closing the steering loop.

The clutch solenoids on GPIO4 and GPIO5 are driven through low-side MOSFETs (high engages) and are the only thing holding the steering wheel and brake pedal in position. They are released at power-up and during reset (including a watchdog reset), and engaged from the first valid command onward.

Steering and brake are both closed-loop on their analog sensors, with the same protections:

- **Soft limit:** at or past the calibrated travel, the axis only steps back inside it.
- **Invalid reading** (near 0 V or 3.3 V): the axis holds still until the reading recovers.
- **Overtravel fault:** stepped past its travel by more than `*_OVERTRAVEL_*`. Latched; the axis holds until the RP2040 is reset.
- **No-progress fault:** after stepping the equivalent of `*_PROGRESS_CHECK_*` in one direction, the reading has not moved at least `*_PROGRESS_MIN_*` that way. Catches a reversed step sign, a slipped or stuck sensor, and a motor stalled against a mechanical stop. Latched like overtravel. The brake's check is paused in the pedal's free travel, while the averaged pressure is less than `BRAKE_PROGRESS_START_RISE_V` (0.02 V) above rest, because the pressure only starts rising late; there the push cap is the only backstop. Past the free travel the brake's check runs every `BRAKE_PROGRESS_CHECK_STEPS` (2400) motor steps and needs the averaged reading to have moved `BRAKE_PROGRESS_MIN_V` (0.004 V), because the pressure rises slowly and the single readings are noisy.

**Brake high-watermark filter** (currently OFF: `BRAKE_HWM_ENABLED 0`; when on: vehicle and bench modes, including the failsafe ramp and the auto-calibration; `BRAKE_HWM_*` in `src/config.h`): once the brake sensor voltage (the average of the last 10 brake readings, 100 ms) is `BRAKE_HWM_ACTIVE_RISE_V` (0.1 V) or more above the rest reading, a push toward applied must keep setting new highs, by at least `BRAKE_HWM_MIN_RISE_V`. If the average hasn't set one for both `BRAKE_HWM_WINDOW_US` (100 ms) and `BRAKE_HWM_WINDOW_STEPS` steps pushed, the motor stops pushing further (status bit 4). Counting steps as well as time keeps a slow approach to a target from reading as a stall. Stepping toward released, the pressure dropping below the active level, or the failsafe starting re-arms it. Pausing before it trips gives the next push a fresh window. Above the active level, pushes toward applied are left to this filter instead of the no-progress fault; below it, and when releasing, the no-progress check works as before. The filter is off while the brake reading is invalid.

**Brake rest reading and push cap** (vehicle and bench modes): while the clutches are released, the averaged brake reading is taken as the pedal at rest (0%); it is latched when they engage, and the step count starts there. The brake never pushes more than `BRAKE_PUSH_MAX_STEPS` (30,000 motor steps, set from measured travel: 0.42 V took about 7,100 to 21,000 steps) beyond that point. It is the backstop if the sensor sticks below the filter's active level: vehicle mode latches a brake overtravel fault (bit 8), bench mode just stops pushing.

**Brake scale** (vehicle mode): currently there is no calibration push (`BRAKE_AUTOCAL_PUSH_ENABLED 0`). When the clutches engage on the first command, 0% is the rest reading and 100% is `BRAKE_FULL_V` (0.42 V, just under the hard limit below), so no command, the failsafe included, aims higher; normal control starts at once; if the first command arrives before the rest average has filled (within about 100 ms of a reset), it waits for it. The brake has no fault below 0% (its rest reading is noisy), and with a 0% target it only releases, never pushes, so noise can't walk it into the pedal. Releasing stops at the bottom of travel. **Travel calibration** (`BRAKE_TRAVEL_CAL_ENABLED`): after the scale is set, the brake pushes at `BRAKE_CAL_PUSH_STEPS_PER_S` until the averaged pressure reaches `BRAKE_FULL_V` (the hard limit still stops any push), then releases to `BRAKE_CAL_FLOOR_BELOW_FULL_STEPS` (7,000) below that point, never below where the clutches engaged. That is the release floor from then on: the pedal springs back to a different place whenever the clutch releases, but the travel from the bite to full is about the same each time, so the floor sits just short of the bite. The throttle is blocked until it's done, and it fails (bit 8) if the push cap is reached first. **Over-pressure latch:** a reading at or above `BRAKE_LATCH_V` (0.46 V) while the brake is stepping latches a brake overtravel fault (bit 8), which blocks pushing until reset (releasing still works); it replaces the old 5%-past-100% margin.

**Brake auto-calibration** (off for now; `BRAKE_AUTOCAL_PUSH_ENABLED 1` restores it): when the clutches engage on the first command, the brake pushes at `BRAKE_AUTOCAL_STEPS_PER_S` until the high-watermark filter trips, and that averaged reading becomes 100%. On the way it records the bite point, where the reading first rose `BRAKE_AUTOCAL_BITE_RISE_V` above rest. It then steps back to just short of the bite point (`BRAKE_AUTOCAL_BITE_BACKOFF_STEPS`) and normal control starts; from then on releasing stops there at the latest, so later pushes don't have to cover the pedal's free travel again.

**Temporary hard pressure limit** (`BRAKE_SENSOR_V_HARD_MAX`, 0.43 V; vehicle and bench modes, failsafe and auto-calibration included): the brake never pushes while the sensor reads at or above it (status bit 4); releasing still works and nothing latches. The auto-calibration takes reaching it as the end of its push (100% is still capped at `BRAKE_FULL_V`), and skips the `BRAKE_AUTOCAL_MIN_SPAN_V` check. Set it to `BRAKE_SENSOR_FAULT_V_MAX` to remove it. If commands stop during the calibration, it stays applied and the failsafe holds it at 100%. Bit 11 is set and throttle blocked until it finishes. It fails, and stays that way until reset, if the rest reading wasn't valid when the clutches engaged, if the push reaches the cap first (bit 8), or if 100% comes out less than `BRAKE_AUTOCAL_MIN_SPAN_V` above rest (bit 9). The pedal must be at rest, with nobody pressing it, from power-up until the first command, and the vehicle must be safe to brake hard then.

A faulted steering axis stays held by its clutch. A faulted brake can't push until reset but still releases when commanded, and its no-progress check only watches pushes (the linkage's slack can hold the pressure while the motor backs off a long way). Throttle is forced to zero while the brake or steering cannot be relied on: a latched fault on either axis (until reset), an invalid reading from either sensor (until it recovers), or either axis uncalibrated (`STEER_CALIBRATED` 0, or the brake auto-calibration not done). The front RPM readings are captured and reported; steering position control uses the analog steering sensor.

## Calibration

Every value to measure is in the **CALIBRATION** block at the top of `src/config.h`. `STEER_CALIBRATED` starts at `0`; while it is, the steering stepper never moves, so placeholder values cannot drive the wheel into a stop, and throttle stays at zero. The brake has no voltages to measure: 0% is the rest reading taken when the clutches engage and 100% is `BRAKE_SENSOR_V_HARD_MAX` (see Brake scale above).

1. Brake: set `BRAKE_TRAVEL_DEG` to the stepper output-shaft rotation from the pedal at rest to the furthest it may ever be pushed, short of the mechanical stop. It is the push cap, the only limit if the brake sensor fails stuck. Confirm the microstep, full-step and brake gear-ratio values in the same block, since the cap is counted in steps.
2. Steering: every mode takes the wheels as straight ahead when the clutches engage (`STEER_AUTO_ZERO`: the first reading that holds steady for `STEER_ZERO_SETTLE_US`), because the motor-side sensor's voltage shifts when the clutch re-engages. Point the wheels straight before the first command. `STEER_SENSOR_V_CENTER` is kept for reference only. The fixed values are the scale (`STEER_SENSOR_V_PER_DEG`, signed; the steering "degrees" are just sensor volts divided by it, and only exist inside the firmware: hosts send and receive volts) and the window, `STEER_LIMIT_V` (0.7 V): the sensor may read at most that far either side of its straight-ahead reading. The sensor is absolute and wraps around through the dead band at the ends of its range (below 0.1 V or above 3.2 V, read as disconnected), so steering only zeroes while straight ahead reads between `STEER_ZERO_V_MIN` and `STEER_ZERO_V_MAX` (0.8 to 2.5 V: the window's edges stay within 0.1 to 3.2 V); otherwise it stays unzeroed with throttle blocked, and teleop says so. Move the motor-side reading into range with the clutch released (bench drive) and engage again. Measure them with `python3 calibrate.py steering` (it switches the board to calibration mode and back): it releases the clutches, you point the wheels straight, it engages them and records the center, then jog with the arrow keys to the furthest point to allow on each side and back to straight. Stop short of the hard stops; the clutch slips there before the motor stalls, which the motor-side sensor can't see. It prints the values for `config.h` and the Pi's `protocol.py`. If the wheels weren't quite straight when the clutches engaged, trim it (D-pad). The position loop is PD (`STEER_PID_KP`, `STEER_PID_KD`) with the step rate's growth capped by `STEER_ACCEL_MAX_STEPS_PER_S2`; slowing and stopping are immediate.
3. The brake pressure reading must rise as the brake is applied (the filter and auto-calibration look for a rising voltage).
4. Lower `STEPPER_MAX_HZ` (e.g. to 300), set `STEER_CALIBRATED` to `1`, rebuild, and command small moves. If the steering heads away from its target it will stop with a no-progress or overtravel fault; flip `STEER_STEP_SIGN`, reset, and try again. For the brake, command a small brake level: if the pedal moves away from applied, or the motor runs with no pressure rise, it stops with a no-progress (bit 9) or overtravel (bit 8) fault; flip `BRAKE_STEP_SIGN`, reset, and try again. In bench mode, right stick up should apply the brake.
5. Check that full brake travel (`BRAKE_STEPS_PER_DEG * BRAKE_TRAVEL_DEG` steps) fits within `STEPPER_MAX_HZ * 1 s`, or the failsafe ramp will take longer than 1 s. Then restore `STEPPER_MAX_HZ`.