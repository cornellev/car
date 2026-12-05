#!/usr/bin/env python3
"""Gamepad (or keyboard) teleoperation for the RP2040 vehicle controller.

    python3 teleop.py                    # drive with a game controller
    python3 teleop.py --input keyboard   # drive with the keyboard
    python3 teleop.py --monitor          # telemetry only, never sends commands
    python3 teleop.py --probe-gamepad    # print raw controller events
    python3 teleop.py --log run.jsonl    # also log each telemetry frame and the command sent
"""

from __future__ import annotations

import argparse
import json
import sys
import time

import protocol
from controls import (BRAKE_CUTS_THROTTLE_PERCENT, MAX_BRAKE_PERCENT, STEER_TRIM_STEP_V,
                      Command, ControlMapper, RumbleCues)
from link import MIN_SEND_HZ, VehicleLink, default_port
from telemetry import telemetry_dict

# If telemetry stops for this long the speed target is forced to zero (and the
# gamepad is disarmed) until the operator acts again.
TELEMETRY_LOST_S = 1.0

GAMEPAD_HELP = [
    "Right trigger: throttle   Left stick: steer   Left trigger: brake (overrides throttle)",
    "Start: arm (throttle released)   B/Circle: disarm   D-pad up/down: speed limit",
    f"D-pad left/right: steering trim ({STEER_TRIM_STEP_V:g} V per press)",
    "Back/Share: toggle clutches (bench mode)   Keyboard: SPACE disarm   Q quit",
    "Bench mode: right stick up/down runs the brake motor toward applied/released",
]
KEYBOARD_HELP = [
    "Up/W faster  Down/S slower  Left/A Right/D steer  C center",
    "B brake +10%  V brake -10%  SPACE stop (speed 0, full brake)  Q quit",
    f"[ ] steering trim left/right ({STEER_TRIM_STEP_V:g} V)   K toggle clutches (bench mode)",
]


def format_telemetry(t: protocol.Telemetry) -> list[str]:
    # Bench mode blocks throttle only for brake commands above 5% and
    # the comms timeout, not for sensor faults or calibration.
    blocked = "" if t.bench_mode else ", throttle blocked"

    def sensor(volts: float, ok: bool, axis: str, at_limit: bool, calibrated: bool) -> str:
        text = f"sensor {volts:5.3f} V " + ("ok" if ok else f"FAULT ({axis} held{blocked})")
        if not calibrated:
            if axis == "steering":
                # Bench mode: steering also reads uncalibrated until
                # zeroed after the clutches engage.
                text += f"   NOT ZEROED/UNCALIBRATED (not driven{blocked})"
            elif t.bench_mode:
                # Bench mode never calibrates the brake (open loop).
                text += "   UNCALIBRATED (bench: open loop, % not used)"
            else:
                # Vehicle mode: before the first command, or the brake
                # scale failed (see the faults).
                text += "   UNCALIBRATED (throttle blocked)"
        if at_limit and axis == "brake":
            # 0%/100%, or the high-watermark filter stopped the push.
            return text + "   AT LIMIT (travel or pressure plateau)"
        return text + ("   AT TRAVEL LIMIT" if at_limit else "")

    lines = [
        f"steering  {t.steering_v:+7.3f} V     "
        f"{sensor(t.steering_volts, t.steer_sensor_ok, 'steering', t.steer_at_limit, t.steer_calibrated)}",
        f"brake     {t.brake_percent:7.2f} %     "
        f"{sensor(t.brake_volts, t.brake_sensor_ok, 'brake', t.brake_at_limit, t.brake_calibrated)}",
        f"throttle  {t.throttle_percent:7.2f} %",
        f"speed     {t.speed_mph:7.2f} mph   "
        f"rpm FL {t.rpm_front_left:5.0f}  FR {t.rpm_front_right:5.0f}  "
        f"BL {t.rpm_back_left:5.0f}  BR {t.rpm_back_right:5.0f}",
        f"clutches  {'ENGAGED' if t.clutches_engaged else 'released'}",
        f"command   {'ACTIVE' if t.command_active else 'inactive'}"
        + (("   FAILSAFE BRAKING (" + ("requested by client" if t.failsafe_requested
                                          else "commands timed out") + ")")
           if t.failsafe_braking else ""),
    ]
    if t.bench_mode:
        lines.insert(0, "BENCH MODE: throttle interlocks off, steering and brake open "
                        "loop (stick = motor speed). Wheels off the ground, not for driving.")
    elif t.calibration_mode:
        lines.insert(0, "CALIBRATE MODE: no throttle, steering jog only "
                        "(python3 mode.py vehicle to drive)")
    if t.faults:
        lines.append("AXIS FAULT (reset the RP2040 to clear): " + ", ".join(t.faults)
                     + "   THROTTLE CUT")
    return lines


def run_monitor(link: VehicleLink) -> int:
    last = None
    try:
        while link.error is None:
            telemetry, age = link.latest_telemetry()
            if telemetry is not None and telemetry is not last:
                last = telemetry
                print("  |  ".join(format_telemetry(telemetry)))
            elif age > TELEMETRY_LOST_S:
                print(f"waiting for telemetry ({link.waiting_hint()})")
                time.sleep(TELEMETRY_LOST_S)
            time.sleep(0.05)
    except KeyboardInterrupt:
        pass
    return 0 if link.error is None else 1


def throttle_hold_reasons(command: Command, telemetry, bench: bool,
                          link_lost: bool) -> list[str]:
    """Everything holding the throttle at zero right now, on the Pi and (from
    telemetry) in the firmware; empty when nothing is."""
    if link_lost:
        return ["link lost: no telemetry"]
    if command.failsafe:
        return ["failsafe requested (controller lost)"]
    reasons = [command.throttle_hold] if command.throttle_hold else []
    if bench and command.bench_brake_percent > BRAKE_CUTS_THROTTLE_PERCENT:
        reasons.append(f"brake stick above {BRAKE_CUTS_THROTTLE_PERCENT:g}%")
    if telemetry is None:
        return reasons + ["no telemetry yet"]
    if not telemetry.command_active:
        reasons.append("firmware not accepting commands (timeout or failsafe)")
    if bench:
        return reasons  # bench mode skips the checks below
    if not telemetry.brake_sensor_ok:
        reasons.append("brake sensor fault")
    if not telemetry.steer_sensor_ok:
        reasons.append("steering sensor fault")
    if telemetry.faults:
        reasons.append("latched fault: " + ", ".join(telemetry.faults) + " (reset to clear)")
    if not telemetry.brake_calibrated:
        reasons.append("brake calibrating: pushing to full, then releasing to the floor"
                       if telemetry.clutches_engaged and not telemetry.faults
                       else "brake not calibrated yet (first command engages the clutches)")
    if not telemetry.steer_calibrated:
        reasons.append(steer_zero_reason(telemetry))
    return reasons


def steer_zero_reason(t) -> str:
    """Why steering isn't zeroed: not engaged yet, or (STEER_ZERO_V_MIN/MAX)
    straight ahead reads too close to the sensor's wrap-around to zero there."""
    if t.steer_wrap_risk:
        return (f"steering not zeroed: {t.steering_volts:.3f} V is too close to the sensor "
                "wrap (see the warning above)")
    return "steering not zeroed yet"


class KeyboardInput:
    def __init__(self, args: argparse.Namespace) -> None:
        self.args = args
        self.steering = 0.0
        self.speed = 0.0
        self.brake = 0.0
        self.steer_sign = -1.0 if args.invert_steering else 1.0
        self.clutches_engaged = True  # bench mode only, toggled with K

    def update(self, key: int, curses) -> Command:
        args = self.args
        trim = 0.0
        if key in (ord("k"), ord("K")):
            self.clutches_engaged = not self.clutches_engaged
        elif key == ord("["):
            trim = self.steer_sign * STEER_TRIM_STEP_V
        elif key == ord("]"):
            trim = -self.steer_sign * STEER_TRIM_STEP_V
        elif key in (curses.KEY_UP, ord("w"), ord("W")):
            self.speed += args.speed_step
        elif key in (curses.KEY_DOWN, ord("s"), ord("S")):
            self.speed -= args.speed_step
        elif key in (curses.KEY_LEFT, ord("a"), ord("A")):
            self.steering += self.steer_sign * args.steer_step_v
        elif key in (curses.KEY_RIGHT, ord("d"), ord("D")):
            self.steering -= self.steer_sign * args.steer_step_v
        elif key in (ord("c"), ord("C")):
            self.steering = 0.0
        elif key in (ord("b"), ord("B")):
            self.brake += 10.0
        elif key in (ord("v"), ord("V")):
            self.brake -= 10.0
        elif key == ord(" "):
            self.speed = 0.0
            self.brake = MAX_BRAKE_PERCENT
        self.speed = max(0.0, min(args.max_speed, self.speed))
        self.steering = max(-args.max_steer_v, min(args.max_steer_v, self.steering))
        self.brake = max(0.0, min(MAX_BRAKE_PERCENT, self.brake))
        hold = ""
        if self.brake > BRAKE_CUTS_THROTTLE_PERCENT:
            self.speed = 0.0
            hold = f"brake above {BRAKE_CUTS_THROTTLE_PERCENT:g}%"
        return Command(self.steering, self.speed, self.brake, trim_v=trim,
                       throttle_hold=hold)

    def stop(self) -> None:
        self.speed = 0.0

    def feedback(self, vehicle_ready: bool) -> None:
        pass

    def status(self) -> list[str]:
        return []


class GamepadInput:
    def __init__(self, args: argparse.Namespace, pad) -> None:
        self.pad = pad
        self.mapper = ControlMapper(args.max_speed, args.max_steer_v, args.speed_step,
                                    args.invert_steering)
        self.cues = RumbleCues()

    def update(self, key: int, curses) -> Command:
        if key == ord(" "):
            self.mapper.disarm()
        return self.mapper.update(self.pad.state())

    @property
    def clutches_engaged(self) -> bool:
        return self.mapper.clutches_engaged

    def stop(self) -> None:
        self.mapper.disarm()

    def feedback(self, vehicle_ready: bool) -> None:
        """Vibrates the controller on ready, arm and disarm."""
        for cue in self.cues.update(self.pad.state().connected, vehicle_ready,
                                    self.mapper.armed):
            self.pad.rumble(cue)

    def status(self) -> list[str]:
        state = self.pad.state()
        if not state.connected:
            return [f"CONTROLLER NOT CONNECTED ({self.pad.error or 'searching'}) - "
                    "failsafe braking requested"]
        armed = "ARMED" if self.mapper.armed else "disarmed - press Start to arm"
        return [f"controller {state.name}   {armed}   "
                f"speed limit {self.mapper.speed_limit:.2f} mph"]


def run_teleop(link: VehicleLink, args: argparse.Namespace, source) -> int:
    import curses  # not available on stock Windows Python; the Pi has it

    help_lines = GAMEPAD_HELP if args.input == "gamepad" else KEYBOARD_HELP

    def ui(screen) -> int:
        curses.curs_set(0)
        screen.timeout(50)

        def put(row: int, text: str, attr: int = 0) -> None:
            try:
                screen.addstr(row, 0, text, attr)
            except curses.error:
                pass  # terminal too small for this row

        # Total trim sent since the steering was last zeroed (the firmware
        # clears its trim then, and caps it the same way): each clutch engage,
        # which in vehicle mode is once per RP2040 reset.
        trim_total = 0.0
        last_logged = None

        while link.error is None:
            key = screen.getch()
            if key in (ord("q"), ord("Q"), 27):
                break

            telemetry, age = link.latest_telemetry()
            link_lost = age > TELEMETRY_LOST_S
            if link_lost:
                source.stop()
            command = source.update(key, curses)
            # Only bench mode (from telemetry) takes clutch requests and a
            # signed brake rate; never send them otherwise.
            bench = telemetry is not None and telemetry.bench_mode
            steering, brake = command.steering_v, command.brake_percent
            speed = 0.0 if link_lost else command.speed_mph
            if bench:
                brake = command.bench_brake_percent
                if brake > BRAKE_CUTS_THROTTLE_PERCENT:
                    speed = 0.0  # the firmware's brake interlock does the same
            if command.failsafe:
                link.request_failsafe(protocol.FAILSAFE_REASON_CONTROLLER_LOST)
            else:
                link.set_command(steering, speed, brake, signed_brake=bench)
            link.set_clutches(source.clutches_engaged if bench else None)
            # The firmware ignores trim until steering is zeroed, so only send
            # it once telemetry shows that.
            zeroed = telemetry is not None and telemetry.steer_calibrated
            if telemetry is not None and not zeroed:
                trim_total = 0.0  # not zeroed yet (or re-zeroing): no trim to keep
            elif command.trim_v and zeroed and not link_lost:
                link.send_steer_trim(command.trim_v)
                trim_total = max(-protocol.STEER_TRIM_MAX_V,
                                 min(protocol.STEER_TRIM_MAX_V, trim_total + command.trim_v))
            source.feedback(telemetry is not None and not link_lost
                            and telemetry.command_active)
            if log is not None and telemetry is not None and telemetry is not last_logged:
                last_logged = telemetry
                log.write(json.dumps({
                    "time": time.time(),
                    "sent": {"failsafe": command.failsafe, "steering_v": steering,
                             "speed_mph": speed, "brake": brake, "bench": bench},
                    **telemetry_dict(telemetry)}) + "\n")
                log.flush()

            screen.erase()
            put(0, f"RP2040 teleop  {args.port}")
            for row, line in enumerate(help_lines, start=1):
                put(row, line)
            row = len(help_lines) + 2
            for line in source.status():
                put(row, line, curses.A_BOLD)
                row += 1
            if command.failsafe:
                put(row, "target    FAILSAFE (firmware cuts throttle, holds steering, "
                         "brakes if the vehicle may be moving)")
            else:
                put(row, f"target    steering {steering:+6.3f} V   "
                         f"speed {speed:5.2f} mph (max {args.max_speed:g})   "
                         + (f"brake motor {brake:+6.1f} % rate" if bench else f"brake {brake:5.1f} %")
                         + (f"   clutches {'ENGAGE' if source.clutches_engaged else 'RELEASE'}"
                            if bench else ""))
            row += 1
            reasons = throttle_hold_reasons(command, telemetry, bench, link_lost)
            trigger = (f"trigger {command.throttle_input * 100:3.0f}%   "
                       if args.input == "gamepad" else "")
            put(row, f"throttle  {trigger}sending {speed:5.2f} mph   "
                     + ("HELD: " + "; ".join(reasons) if reasons else "not held"),
                curses.A_BOLD if reasons else 0)
            row += 1
            put(row, f"steering trim {trim_total:+.4f} V "
                     f"({'left' if trim_total > 0 else 'right' if trim_total < 0 else 'none'}; "
                     "clears when the RP2040 resets)")
            row += 2
            if link_lost:
                put(row, "LINK LOST - no telemetry, speed held at 0", curses.A_REVERSE)
            elif telemetry is not None and telemetry.steer_wrap_risk:
                put(row, protocol.steer_wrap_alert(telemetry.steering_volts), curses.A_REVERSE)
            row += 1
            if telemetry is not None:
                for line in format_telemetry(telemetry):
                    put(row, line)
                    row += 1
                if not link_lost and not telemetry.command_active:
                    put(row, "vehicle is not accepting commands yet", curses.A_BOLD)
            row += 2
            stats = link.stats
            counters = (f"sent {stats.commands_sent}  failsafe {stats.failsafe_sent}"
                        f"  frames ok {stats.good_frames}"
                        f"  bad {stats.bad_frames}  ignored {stats.ignored_frames}")
            if telemetry is not None:
                counters += f"  telemetry age {age:4.1f}s"
            put(row, counters)
            screen.refresh()
        return 0 if link.error is None else 1

    log = open(args.log, "a", encoding="utf-8") if args.log else None
    try:
        return curses.wrapper(ui)
    finally:
        if log is not None:
            log.close()


def wait_for_straight_wheels(port: str) -> bool:
    """The firmware takes the steering reading just after the clutches engage
    (on the first command) as straight ahead (0 V). If they are released, has the operator
    point the wheels straight ahead first. False if cancelled."""
    telemetry = None
    with VehicleLink(port, send_commands=False) as link:
        end = time.monotonic() + 3.0
        while telemetry is None and time.monotonic() < end and link.error is None:
            latest, age = link.latest_telemetry()
            if latest is not None and age < TELEMETRY_LOST_S:
                telemetry = latest
            time.sleep(0.05)
    if telemetry is not None and telemetry.calibration_mode:
        print("The RP2040 is in calibrate mode (no throttle, steering jog only).\n"
              "Switch to vehicle mode to drive: python3 mode.py vehicle "
              "(or power-cycle it)")
        return False
    # Engaged: still zeroed from when they engaged. No telemetry: teleop shows it.
    if telemetry is None or telemetry.clutches_engaged:
        return True
    print("The clutches are released. They engage on the first command,\n"
          "and the steering reading at that moment becomes straight ahead (0 V).\n"
          "Point the wheels STRAIGHT AHEAD, then press Enter (Ctrl+C to quit).")
    try:
        input()
    except (KeyboardInterrupt, EOFError):
        return False
    return True


def parse_args(argv: list[str]) -> argparse.Namespace:
    # No abbreviations: the old degree flags (--max-steer, --steer-step) must
    # not pass as the volt ones.
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--port", help="serial device (default: auto-detect the teleop "
                                       "board, else /dev/ttyACM0)")
    parser.add_argument("--input", choices=("gamepad", "keyboard"), default="gamepad")
    parser.add_argument("--gamepad", help="evdev device, e.g. /dev/input/event3, or on "
                                          "Windows an XInput slot 0-3 "
                                          "(default: first controller found)")
    parser.add_argument("--probe-gamepad", action="store_true",
                        help="print raw controller events and exit")
    parser.add_argument("--monitor", action="store_true",
                        help="print telemetry only; never send commands")
    parser.add_argument("--log", metavar="FILE",
                        help="append each telemetry frame, with the command being sent, "
                             "to FILE as JSON lines")
    parser.add_argument("--rate", type=float, default=20.0,
                        help=f"command rate in Hz (min {MIN_SEND_HZ:g}, default 20)")
    parser.add_argument("--max-speed", type=float, default=10.0,
                        help="operator speed ceiling in mph "
                             f"(firmware cap {protocol.SPEED_MAX_MPH:g}, default 10)")
    parser.add_argument("--max-steer-v", type=float, default=protocol.STEER_LIMIT_V,
                        help="steering limit at full stick, in steering sensor volts from "
                             "straight ahead (default and firmware cap "
                             f"{protocol.STEER_LIMIT_V:g}, the whole window)")
    parser.add_argument("--speed-step", type=float, default=1.0,
                        help="mph per key press / D-pad press (default 1)")
    parser.add_argument("--steer-step-v", type=float, default=0.013,
                        help="keyboard steering step per key press, in sensor volts "
                             "(default 0.013)")
    parser.add_argument("--invert-steering", action="store_true",
                        help="swap left/right if the vehicle steers backwards")
    args = parser.parse_args(argv)

    args.max_speed = max(0.0, min(protocol.SPEED_MAX_MPH, args.max_speed))
    args.max_steer_v = max(0.0, min(protocol.STEER_LIMIT_V, args.max_steer_v))
    return args


def load_gamepad():
    """The controller reader for this platform: evdev on the Pi, XInput on Windows."""
    if sys.platform == "win32":
        import gamepad_windows as gamepad
    else:
        import gamepad
    return gamepad


def main(argv: list[str]) -> int:
    args = parse_args(argv)
    if args.probe_gamepad:
        load_gamepad().probe(args.gamepad)
        return 0
    try:
        args.port = default_port(args.port)
        if not args.monitor and not wait_for_straight_wheels(args.port):
            return 1
        with VehicleLink(args.port, send_hz=args.rate,
                         send_commands=not args.monitor) as link:
            if args.monitor:
                result = run_monitor(link)
            elif args.input == "keyboard":
                result = run_teleop(link, args, KeyboardInput(args))
            else:
                with load_gamepad().Gamepad(args.gamepad) as pad:
                    result = run_teleop(link, args, GamepadInput(args, pad))
            if link.error is not None:
                print(f"serial link failed: {link.error}", file=sys.stderr)
            return result
    except (OSError, ValueError) as error:
        print(f"error: {error}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
