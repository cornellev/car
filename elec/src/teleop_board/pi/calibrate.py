#!/usr/bin/env python3
"""Guided steering sensor calibration.

    python3 calibrate.py steering       # calibrate mode; jog with the arrow keys
    python3 calibrate.py steering --write ../src/config.h   # from pi/ in the monorepo

The brake needs no calibration run: vehicle mode takes the rest
reading as 0% and BRAKE_SENSOR_V_HARD_MAX as 100% when the clutches engage.

steering: measures the sensor voltage straight ahead (STEER_SENSOR_V_CENTER,
kept for reference; every mode now takes the wheels as straight ahead when
the clutches engage) and how far each side may turn from it. The sensor is on the motor side of the
clutch, so its voltage straight ahead can shift when the clutch re-engages:
re-run this if straight ahead has drifted. It switches the board to calibrate
mode (no throttle, brake held, the clutches engage only when this asks) and
back to vehicle mode when it ends, Ctrl+C included; the vehicle must be
stopped for either switch. It releases the clutches, you point the
wheels straight, press Enter to engage, then jog with the arrow keys to the
furthest point to allow on each side, short of the hard stop. Never jog into
the stop: the clutch slips there and the reading stops meaning anything. Run
it again any time; it releases the clutches itself.

Positions are in sensor volts from straight ahead, + = left, as on the wire.
It prints lines for the firmware's src/config.h (../src/config.h from this
folder in the monorepo) and the mirror in protocol.py. --write sets them in
that config.h (comments kept) and in the protocol.py next to this script. STEER_CALIBRATED and the step sign are left
to you. Don't run this alongside
teleop.py, telemetry.py or bench.py; they share the serial port.
"""

from __future__ import annotations

import argparse
import os
import re
import statistics
import sys
import time
from dataclasses import dataclass
from typing import Callable, Optional

import protocol
from link import VehicleLink, default_port, temporary_mode

FRESH_S = 0.5          # telemetry older than this is ignored
SAMPLE_S = 1.5         # averaging window per point (about 30 telemetry frames at 20 Hz)
STEADY_V = 0.02        # spread above this while sampling means it was moving
# Steering, in sensor volts from straight ahead (5 and 3 of the firmware's
# old "degrees" at 0.006715 V each).
MIN_STEER_V = 0.034    # each limit must be at least this far from 0
RETURN_WARN_V = 0.020  # straight ahead again should read about 0
ENGAGE_SETTLE_S = 0.5  # after the clutch engages, before reading straight ahead
# The firmware treats readings outside these as a disconnected or shorted
# sensor (STEER/BRAKE_SENSOR_FAULT_V_* in config.h).
SENSOR_V_MIN = 0.1
SENSOR_V_MAX = 3.2

# Steering jog: calibrate mode's step rate is the commanded value's share of
# STEER_LIMIT_V times CALIBRATE_STEER_MAX_STEPS_PER_S (500 steps/s, a cap in
# the firmware), so these fractions of it are the jog speeds. At 17.8 steps
# per sensor degree (config.h, STEER_GEAR_RATIO) and 0.006715 V per degree,
# 500 steps/s is about 0.19 V/s at the sensor.
FULL_JOG_V_PER_S = 0.19
JOG_SPEEDS = (0.04, 0.08, 0.12, 0.2, 0.32, 0.48, 0.72, 1.0)
JOG_DEFAULT = 2        # index into JOG_SPEEDS: 0.12, about 0.023 V/s
# A tap (or the start of a hold) nudges at JOG_SPEEDS[0] for JOG_TAP_S, which
# covers the terminal's delay before key repeat starts. Once repeats arrive the
# jog runs at the selected speed and stops JOG_REPEAT_S after the last one, so
# at full speed it coasts up to about 0.04 V after release.
JOG_TAP_S = 0.6
JOG_REPEAT_S = 0.2
STEADY_TIMEOUT_S = 5.0  # straight ahead: keep trying for a steady reading this long

PROTOCOL_PY = os.path.join(os.path.dirname(os.path.abspath(__file__)), "protocol.py")


@dataclass
class SteeringResult:
    center_v: float         # sensor reading straight ahead (absolute volts)
    # The rest are sensor volts from straight ahead, + = left (the wire's units).
    min_v: float            # right limit, negative
    max_v: float            # left limit, positive
    v_per_deg: float        # signed: volts per degree of left turn, for config.h
    return_v: Optional[float]  # straight ahead again, should be about 0
    step_sign_flipped: Optional[bool]  # True: the left arrow turned it right


def steering_result(zero_v: float, right_v: float, left_v: float,
                    return_v: Optional[float], v_per_deg_magnitude: float,
                    left_jog_dv: float) -> SteeringResult:
    """Limits from the sensor readings (absolute volts) straight ahead and at
    each side. The sensor runs whichever way the right and left readings say;
    left_jog_dv is the voltage change seen while the left arrow was held (0
    if never). v_per_deg_magnitude only sizes config.h's STEER_SENSOR_V_PER_DEG."""
    sign = 1.0 if left_v > right_v else -1.0
    flipped = None
    if left_jog_dv != 0.0:
        # Jogging left should turn left, i.e. move the voltage by +sign.
        flipped = left_jog_dv * sign < 0.0
    return SteeringResult(
        center_v=zero_v,
        min_v=(right_v - zero_v) * sign,
        max_v=(left_v - zero_v) * sign,
        v_per_deg=sign * abs(v_per_deg_magnitude),
        return_v=None if return_v is None else (return_v - zero_v) * sign,
        step_sign_flipped=flipped)


def check_steering(r: SteeringResult) -> list[str]:
    problems = []
    if r.min_v > -MIN_STEER_V:
        problems.append(f"right limit reads {r.min_v:+.3f} V from straight ahead "
                        f"(should be below {-MIN_STEER_V:g}): jogged the wrong way, or "
                        "the clutch slipped?")
    if r.max_v < MIN_STEER_V:
        problems.append(f"left limit reads {r.max_v:+.3f} V from straight ahead "
                        f"(should be above {MIN_STEER_V:g}): jogged the wrong way, or "
                        "the clutch slipped?")
    return problems


def limit_volts(r: SteeringResult) -> tuple[float, float]:
    """How far each recorded limit is from straight ahead, in sensor volts
    (right, left)."""
    return abs(r.min_v), abs(r.max_v)


def steering_values(r: SteeringResult) -> dict[str, str]:
    """config.h literals. The firmware's window is symmetric (STEER_LIMIT_V),
    so it takes the nearer of the two limits."""
    return {"STEER_SENSOR_V_CENTER": f"{r.center_v:.3f}f",
            "STEER_LIMIT_V": f"{min(limit_volts(r)):.3f}f",
            "STEER_SENSOR_V_PER_DEG": f"{r.v_per_deg:.6f}f"}


def config_lines(values: dict[str, str]) -> list[str]:
    return [f"#define {name:<24} {value}" for name, value in values.items()]


def update_config(text: str, values: dict[str, str]) -> str:
    """Sets the value on each '#define NAME value  // comment' line of config.h
    text (a number, optionally in parentheses), keeping the spacing and comment."""
    for name, value in values.items():
        pattern = re.compile(rf"^(#define {name}\s+)\(?[-+0-9.]+f?\)?", re.MULTILINE)
        if len(pattern.findall(text)) != 1:
            raise ValueError(f"expected exactly one '#define {name} <number>' line in config.h")
        text = pattern.sub(lambda m: m.group(1) + value, text)
    return text


def update_protocol(text: str, values: dict[str, float]) -> str:
    """Sets 'NAME = number' lines of protocol.py text."""
    for name, value in values.items():
        pattern = re.compile(rf"^({name}\s*=\s*)[-+0-9.]+", re.MULTILINE)
        if len(pattern.findall(text)) != 1:
            raise ValueError(f"expected exactly one '{name} = <number>' line in protocol.py")
        text = pattern.sub(lambda m: m.group(1) + repr(value), text)
    return text


def fresh(link: VehicleLink) -> Optional[protocol.Telemetry]:
    telemetry, age = link.latest_telemetry()
    return telemetry if telemetry is not None and age < FRESH_S else None


def wait_ready(link: VehicleLink) -> protocol.Telemetry:
    end = time.monotonic() + 3.0
    while time.monotonic() < end and link.error is None:
        telemetry = fresh(link)
        if telemetry is not None:
            return telemetry
        time.sleep(0.05)
    raise RuntimeError("no telemetry from the RP2040 (is it running the firmware?)")


def average(link: VehicleLink, volts: Callable[[protocol.Telemetry], float],
            tick: Callable[[], None] = lambda: None) -> tuple[Optional[float], str]:
    """Averages SAMPLE_S of readings: (volts, message), volts None if unusable."""
    samples, last = [], None
    end = time.monotonic() + SAMPLE_S
    while time.monotonic() < end:
        telemetry = fresh(link)
        if telemetry is not None and telemetry is not last:
            last = telemetry
            samples.append(volts(telemetry))
        tick()
        time.sleep(0.02)
    if len(samples) < 3:
        return None, "not enough telemetry; try again."
    mean, spread = statistics.mean(samples), max(samples) - min(samples)
    if not SENSOR_V_MIN <= mean <= SENSOR_V_MAX:
        return None, (f"{mean:.3f} V is outside {SENSOR_V_MIN}-{SENSOR_V_MAX} V, which the "
                      "firmware treats as a disconnected sensor; check wiring and try again.")
    if spread > STEADY_V:
        return None, f"reading moved {spread:.3f} V while sampling; hold still and try again."
    return mean, f"recorded {mean:.3f} V ({len(samples)} samples, spread {spread:.3f} V)"


# ---- steering ------------------------------------------------------------

class Jog:
    """Hold-to-jog from terminal key events (there are no key-up events)."""

    def __init__(self) -> None:
        self.direction = 0      # +1 left, -1 right, 0 stopped
        self.repeating = False  # key repeats arriving: run at the selected speed
        self._until = 0.0

    def press(self, direction: int, now: float) -> None:
        if direction == self.direction and now <= self._until:
            self.repeating = True
            self._until = now + JOG_REPEAT_S
        else:
            self.direction, self.repeating = direction, False
            self._until = now + JOG_TAP_S

    def stop(self) -> None:
        self.direction, self.repeating = 0, False

    def fraction(self, now: float, selected: float) -> float:
        """Signed share of calibrate mode's full steering rate to command."""
        if now > self._until:
            self.stop()
        if self.direction == 0:
            return 0.0
        return self.direction * (selected if self.repeating else JOG_SPEEDS[0])


STEER_STEPS = [
    ("right", "Jog RIGHT to the furthest point to allow (short of the hard stop)"),
    ("left", "Jog LEFT to the furthest point to allow (short of the hard stop)"),
    ("return", "Jog back to STRAIGHT AHEAD (checks the clutch didn't slip)"),
]


def run_steering(port: str, v_per_deg: float) -> Optional[SteeringResult]:
    with VehicleLink(port, send_commands=False) as link:
        telemetry = wait_ready(link)
    if not telemetry.calibration_mode:
        # main() switches modes; this guards against the board resetting since.
        raise RuntimeError(f"needs calibrate mode, but the board is in "
                           f"{telemetry.mode_name} mode (python3 mode.py calibrate)")
    if telemetry.clutches_engaged:
        print("The clutches are engaged. Continuing releases them: the steering wheel "
              "turns freely\nand the brake pedal is let go. Press Enter to continue "
              "(Ctrl+C to quit).")
        input()

    import curses  # windows-curses on Windows (requirements.txt)

    with VehicleLink(port, send_hz=20) as link:
        # Steering 0 is a zero jog rate. Calibrate mode never applies
        # throttle or drives the brake, and engages the clutches only on request.
        link.set_command(0.0, 0.0, 0.0)
        link.set_clutches(False)
        end = time.monotonic() + 3.0
        while time.monotonic() < end:
            t = fresh(link)
            if t is not None and t.command_active and not t.clutches_engaged:
                break
            time.sleep(0.05)
        else:
            raise RuntimeError("the RP2040 isn't accepting commands, or won't release "
                               "the clutches")

        print("CALIBRATE MODE: the jog has no travel limits. Watch the wheels, stop\n"
              "short of the hard stops, keep the e-stop in reach.\n\n"
              "The clutches are released. Point the wheels STRAIGHT AHEAD by hand, then\n"
              "press Enter to engage them (Ctrl+C to quit).")
        input()
        link.set_clutches(True)
        end = time.monotonic() + 3.0
        while time.monotonic() < end:
            t = fresh(link)
            if t is not None and t.clutches_engaged and t.steer_sensor_ok:
                break
            time.sleep(0.05)
        else:
            raise RuntimeError("the clutches didn't engage, or the steering sensor reads "
                               "invalid with them engaged")
        # The sensor may still be settling: retry until one window is steady.
        time.sleep(ENGAGE_SETTLE_S)
        end = time.monotonic() + STEADY_TIMEOUT_S
        zero_v = None
        while zero_v is None and time.monotonic() < end:
            zero_v, message = average(link, lambda t: t.steering_volts)
            print(f"straight ahead: {message}")
        if zero_v is None:
            raise RuntimeError("couldn't get a steady straight-ahead reading; run this "
                               "again")
        return curses.wrapper(lambda screen: steering_jog(screen, curses, link, zero_v,
                                                          v_per_deg))


def steering_jog(screen, curses, link: VehicleLink, zero_v: float,
                 v_per_deg: float) -> Optional[SteeringResult]:
    curses.curs_set(0)
    screen.timeout(50)
    speed = JOG_DEFAULT
    jogger = Jog()
    readings: dict[str, float] = {}
    left_jog_dv = 0.0
    last_v: Optional[float] = None
    message = ""

    def jog(fraction: float) -> None:
        link.set_command(fraction * protocol.STEER_LIMIT_V, 0.0, 0.0)

    def put(row: int, text: str, attr: int = 0) -> None:
        try:
            screen.addstr(row, 0, text, attr)
        except curses.error:
            pass

    def draw() -> None:
        t = fresh(link)
        screen.erase()
        step = STEER_STEPS[len(readings)][1]
        put(0, "Steering limits (calibrate mode, open loop, NO travel limits)",
            curses.A_BOLD)
        put(2, step + ".", curses.A_BOLD)
        put(3, "Hold Left/Right (or A/D) to jog, tap to nudge   +/- speed   Enter record   Q quit")
        moving = {1: "LEFT", -1: "RIGHT"}.get(jogger.direction, "stopped")
        if jogger.direction and not jogger.repeating:
            moving += " (nudge)"
        put(4, f"jog speed {JOG_SPEEDS[speed] * 100:.0f}% "
               f"(about {JOG_SPEEDS[speed] * FULL_JOG_V_PER_S:.3f} V/s)   {moving}")
        if t is None:
            put(6, "no telemetry", curses.A_REVERSE)
        else:
            put(6, f"sensor {t.steering_volts:.3f} V   {t.steering_volts - zero_v:+.3f} V "
                   "from straight (sign not known until both sides are recorded)")
            if not t.clutches_engaged:
                put(7, "CLUTCHES RELEASED - quit (Q) and run this again", curses.A_REVERSE)
        for row, (name, volts) in enumerate(readings.items(), start=9):
            put(row, f"{name:<7} {volts:.3f} V")
        put(13, message)
        screen.refresh()

    while link.error is None:
        key = screen.getch()
        now = time.monotonic()
        if key in (ord("q"), ord("Q"), 27):
            link.set_command(0.0, 0.0, 0.0)
            return None
        if key in (curses.KEY_LEFT, ord("a"), ord("A")):
            jogger.press(1, now)
        elif key in (curses.KEY_RIGHT, ord("d"), ord("D")):
            jogger.press(-1, now)
        elif key in (ord("+"), ord("=")):
            speed = min(len(JOG_SPEEDS) - 1, speed + 1)
        elif key in (ord("-"), ord("_")):
            speed = max(0, speed - 1)
        jog(jogger.fraction(now, JOG_SPEEDS[speed]))
        direction = jogger.direction

        t = fresh(link)
        if t is not None:
            if last_v is not None and direction == 1:
                left_jog_dv += t.steering_volts - last_v
            last_v = t.steering_volts

        if key in (curses.KEY_ENTER, 10, 13):
            jogger.stop()
            jog(0.0)
            message = "recording..."
            draw()
            time.sleep(0.3)  # let the motor stop
            value, message = average(link, lambda t: t.steering_volts)
            if value is not None:
                readings[STEER_STEPS[len(readings)][0]] = value
                if len(readings) == len(STEER_STEPS):
                    return steering_result(zero_v, readings["right"], readings["left"],
                                           readings["return"], v_per_deg, left_jog_dv)
        draw()
    raise RuntimeError(f"serial link failed: {link.error}")


# ---- main ----------------------------------------------------------------

def parse_args(argv: list[str]) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("axis", choices=("steering",))
    parser.add_argument("--port", help="serial device (default: auto-detect the teleop board, "
                                       "else /dev/ttyACM0)")
    parser.add_argument("--write", metavar="CONFIG_H",
                        help="set the values in the firmware's src/config.h, which is "
                             "../src/config.h from this folder in the monorepo (and in "
                             "the protocol.py next to this script)")
    parser.add_argument("--v-per-deg", type=float, default=protocol.STEER_SENSOR_V_PER_DEG,
                        help="steering sensor volts per degree, for config.h's "
                             "STEER_SENSOR_V_PER_DEG (default: protocol.py's mirror of it; "
                             "only its size is used, the sign is measured)")
    return parser.parse_args(argv)


def main(argv: list[str]) -> int:
    args = parse_args(argv)
    protocol_values: dict[str, float] = {}
    try:
        port = default_port(args.port)
        # Back to vehicle mode however this ends (the reboot releases the clutches).
        with temporary_mode(port, protocol.MODE_CALIBRATE) as switch:
            result = run_steering(switch.port, args.v_per_deg)
        if result is None:
            print("cancelled")
            return 1
        problems = check_steering(result)
        for problem in problems:
            print(f"PROBLEM: {problem}")
        if problems:
            print("Nothing written. Run this again.")
            return 1
        if result.return_v is not None and abs(result.return_v) > RETURN_WARN_V:
            print(f"WARNING: straight ahead again read {result.return_v:+.3f} V "
                  "(the clutch may have slipped, or straight ahead was eyeballed "
                  "differently); consider running this again.")
        if result.step_sign_flipped:
            print("NOTE: the left arrow turned the wheels RIGHT: flip STEER_STEP_SIGN "
                  "in config.h.")
        values = steering_values(result)
        right_v, left_v = limit_volts(result)
        print(f"limits: right {right_v:.3f} V, left {left_v:.3f} V from straight ahead "
              f"(STEER_LIMIT_V takes the nearer, {min(right_v, left_v):.3f} V)")
        protocol_values = {"STEER_LIMIT_V": round(min(right_v, left_v), 3),
                           "STEER_SENSOR_V_PER_DEG": round(result.v_per_deg, 6)}
    except (OSError, RuntimeError, ValueError) as error:
        print(f"\nerror: {error}", file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        print("\ncancelled")
        return 1

    print("\nFor the CALIBRATION block of src/config.h:\n")
    print("\n".join(config_lines(values)))
    if protocol_values:
        print("\nand protocol.py (the Pi clamps to these too):\n")
        print("\n".join(f"{name} = {value!r}" for name, value in protocol_values.items()))
    if args.write:
        with open(args.write, encoding="utf-8", newline="") as file:
            text = file.read()
        with open(args.write, "w", encoding="utf-8", newline="") as file:
            file.write(update_config(text, values))
        print(f"\nupdated {args.write}")
        if protocol_values:
            with open(PROTOCOL_PY, encoding="utf-8", newline="") as file:
                text = file.read()
            with open(PROTOCOL_PY, "w", encoding="utf-8", newline="") as file:
                file.write(update_protocol(text, protocol_values))
            print(f"updated {PROTOCOL_PY}")
    print("\nThe board is back in vehicle mode (run this again to redo it).")
    print("Rebuild and flash the firmware. Set STEER_CALIBRATED to 1 once the gear and "
          "step-sign values are also confirmed (firmware README, Calibration).")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
