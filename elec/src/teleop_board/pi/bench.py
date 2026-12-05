#!/usr/bin/env python3
"""Bench checks for the RP2040 link and actuators, runnable over SSH.

    python3 bench.py record [--seconds 60]   # sensor/RPM summary, listen-only
    python3 bench.py link                    # commands, both failsafes, recovery
    python3 bench.py hold [--seconds 6]      # engage the clutches, hold steering
    python3 bench.py steer --delta-v 0.034   # small steering move, then back

`record` never sends anything. `link`, `hold` and `steer` send commands, which
engage both clutches until the RP2040 is reset (power cycle, mode switch or
flash.sh). They need vehicle mode (closed-loop steering) and switch the board
to it first if it's in bench or calibrate mode. They always command the
steering position the wheel is already at (plus --delta-v for `steer`),
never 0, so a calibrated steering axis never swings to center. Steering is in
sensor volts from straight ahead, + = left, as on the wire.
Don't run this alongside teleop.py or telemetry.py; they share the serial port.
"""

from __future__ import annotations

import argparse
import statistics
import sys
import time
from typing import Callable, Optional

import protocol
from link import VehicleLink, default_port, set_mode

FRESH_S = 0.5            # telemetry older than this is ignored
ACTIVE_TIMEOUT_S = 4.0   # first command to the firmware reporting it active
FAILSAFE_TIMEOUT_S = 1.5  # firmware times out 0.5 s after the last command
# Steering, in sensor volts (1.5 and 2 of the firmware's old "degrees" at
# 0.006715 V each).
STEER_TOLERANCE_V = 0.010
STEER_LIMIT_MARGIN_V = 0.013
STEER_DELTA_V = 0.034    # `steer` default move (5 old "degrees")
ZERO_TIMEOUT_S = 3.0     # firmware zeroes after 0.5 s of steady readings


class Checks:
    def __init__(self) -> None:
        self.failed = 0

    def check(self, ok: bool, text: str) -> bool:
        print(f"  [{'PASS' if ok else 'FAIL'}] {text}", flush=True)
        if not ok:
            self.failed += 1
        return ok

    def result(self) -> int:
        print("ALL CHECKS PASSED" if self.failed == 0 else f"{self.failed} CHECK(S) FAILED")
        return 0 if self.failed == 0 else 1


def wait_for(link: VehicleLink, predicate: Callable[[protocol.Telemetry], bool],
             timeout: float) -> Optional[protocol.Telemetry]:
    """Returns the first fresh telemetry matching predicate, or None on timeout."""
    end = time.monotonic() + timeout
    while time.monotonic() < end and link.error is None:
        telemetry, age = link.latest_telemetry()
        if telemetry is not None and age < FRESH_S and predicate(telemetry):
            return telemetry
        time.sleep(0.02)
    return None


def current(link: VehicleLink) -> protocol.Telemetry:
    telemetry = wait_for(link, lambda t: True, 2.0)
    if telemetry is None:
        raise RuntimeError("no telemetry from the RP2040 (is it running?)")
    return telemetry


def describe(t: protocol.Telemetry) -> str:
    return (f"steer {t.steering_v:+.3f} V (sensor {t.steering_volts:.3f} V)  "
            f"brake {t.brake_percent:5.1f}%  throttle {t.throttle_percent:.1f}%  "
            f"cmd={t.command_active} failsafe={t.failsafe_braking} "
            f"faults={','.join(t.faults) or 'none'}")


def steer_target(start: float, delta: float, low: float = -protocol.STEER_LIMIT_V,
                 high: float = protocol.STEER_LIMIT_V,
                 margin: float = STEER_LIMIT_MARGIN_V) -> Optional[float]:
    """start + delta, or None if that lands within margin of a travel limit."""
    target = start + delta
    if not low + margin <= target <= high - margin:
        return None
    return target


def summarize(rows: list[tuple], bucket_s: float = 1.0) -> list[str]:
    """rows: (seconds, telemetry). One line per bucket: means and ranges."""
    buckets: dict[int, list[protocol.Telemetry]] = {}
    for seconds, telemetry in rows:
        buckets.setdefault(int(seconds // bucket_s), []).append(telemetry)
    lines = []
    for index in sorted(buckets):
        ts = buckets[index]
        steer_v = [t.steering_volts for t in ts]
        brake_v = [t.brake_volts for t in ts]
        lines.append(
            f"{index * bucket_s:5.0f}s  "
            f"steer {statistics.mean(t.steering_v for t in ts):+6.3f} V, sensor "
            f"{statistics.mean(steer_v):.3f} V [{min(steer_v):.3f}..{max(steer_v):.3f}]  "
            f"brake {statistics.mean(t.brake_percent for t in ts):5.1f}% "
            f"{statistics.mean(brake_v):.3f} V [{min(brake_v):.3f}..{max(brake_v):.3f}]  "
            f"rpm BL {max(t.rpm_back_left for t in ts):4.0f} BR {max(t.rpm_back_right for t in ts):4.0f} "
            f"FL {max(t.rpm_front_left for t in ts):4.0f} FR {max(t.rpm_front_right for t in ts):4.0f}  "
            f"speed max {max(t.speed_mph for t in ts):4.1f} mph")
    return lines


def steering_problem(t: protocol.Telemetry) -> Optional[str]:
    """Why commanding "hold where it is" would move a calibrated steering axis.

    The firmware clamps targets to the travel, so holding a position outside it
    (or one from an invalid reading) would drive the motor toward the limit.
    """
    if not t.steer_calibrated:
        return None  # an uncalibrated axis never steps
    if not t.steer_sensor_ok:
        return f"steering sensor reading invalid ({t.steering_volts:.3f} V)"
    if not -protocol.STEER_LIMIT_V <= t.steering_v <= protocol.STEER_LIMIT_V:
        return (f"steering reads {t.steering_v:+.3f} V from straight ahead (sensor "
                f"{t.steering_volts:.3f} V), outside the +/-{protocol.STEER_LIMIT_V:g} V "
                "travel; check the sensor mounting, wiring and ground, or recalibrate")
    return None


def require_idle(port: str) -> protocol.Telemetry:
    with VehicleLink(port, send_commands=False) as link:
        telemetry = current(link)
    # Bench and calibrate modes read the steering command as a motor rate,
    # not a target position, so "hold it here" would keep turning.
    if not telemetry.vehicle_mode:
        raise RuntimeError(f"needs vehicle mode, but the board is in {telemetry.mode_name} "
                           "mode (bench and calibrate run steering open loop): "
                           "python3 mode.py vehicle")
    if telemetry.host_link_active:
        raise RuntimeError("another program is already sending commands (teleop.py?)")
    if telemetry.faults:
        raise RuntimeError(f"faults already latched ({', '.join(telemetry.faults)}); "
                           "reset the RP2040 first (sh flash.sh)")
    problem = steering_problem(telemetry)
    if problem:
        raise RuntimeError(f"not sending commands: {problem}")
    return telemetry


def ensure_vehicle_mode(port: str) -> str:
    """Switches the board to vehicle mode if it isn't; returns its port (a
    reboot can move it)."""
    switch = set_mode(port, protocol.MODE_VEHICLE)
    if switch.changed:
        print(f"switched the board from {protocol.mode_name(switch.previous)} to vehicle "
              "mode (the reboot released the clutches)")
    return switch.port


def run_record(port: str, seconds: float) -> int:
    rows = []
    with VehicleLink(port, send_commands=False) as link:
        print(f"recording {seconds:g} s (listen-only)...", flush=True)
        start = time.monotonic()
        last = None
        while time.monotonic() - start < seconds and link.error is None:
            telemetry, _ = link.latest_telemetry()
            if telemetry is not None and telemetry is not last:
                last = telemetry
                rows.append((time.monotonic() - start, telemetry))
            time.sleep(0.02)
    if not rows:
        print("no telemetry received")
        return 1
    print("\n".join(summarize(rows)))
    return 0


def run_link(port: str) -> int:
    checks = Checks()
    before = require_idle(port)
    hold = before.steering_v
    print(f"before: {describe(before)}")
    print(f"sending commands: steering {hold:+.3f} V (where it is), speed 0, brake 0")
    with VehicleLink(port, send_hz=20) as link:
        link.set_command(hold, 0.0, 0.0)
        checks.check(wait_for(link, lambda t: t.command_active, ACTIVE_TIMEOUT_S) is not None,
                     "firmware accepts commands")
        end = time.monotonic() + 2.0
        steady = True
        while time.monotonic() < end:
            telemetry, age = link.latest_telemetry()
            if age < FRESH_S and not telemetry.command_active:
                steady = False
            time.sleep(0.05)
        checks.check(steady, "stays active for 2 s")
        telemetry = current(link)
        checks.check(telemetry.throttle_percent == 0.0, "throttle stays at 0")
        checks.check(not telemetry.faults, f"no axis faults ({describe(telemetry)})")

        # The firmware only brakes in failsafe if the vehicle may be moving
        # (a wheel turning, or throttle in the last few seconds); on the
        # bench with the wheels still it just cuts throttle.
        link.request_failsafe(protocol.FAILSAFE_REASON_CONTROLLER_LOST)
        checks.check(wait_for(link, lambda t: t.failsafe_requested and not t.command_active
                              and t.throttle_percent == 0.0, FAILSAFE_TIMEOUT_S) is not None,
                     "requested failsafe takes effect (throttle cut)")
        link.set_command(hold, 0.0, 0.0)
        checks.check(wait_for(link, lambda t: t.command_active and not t.failsafe_requested,
                              FAILSAFE_TIMEOUT_S) is not None,
                     "normal control resumes after failsafe request")
        checks.check(link.stats.bad_frames == 0 and link.stats.ignored_frames == 0,
                     f"no corrupted or unexpected frames ({link.stats})")
    with VehicleLink(port, send_commands=False) as link:
        stopped = wait_for(link, lambda t: not t.host_link_active and not t.command_active,
                           FAILSAFE_TIMEOUT_S)
        checks.check(stopped is not None, "commands stopping starts the failsafe")
        if stopped is not None:
            print(f"  failsafe {'is braking' if stopped.failsafe_braking else 'not braking'} "
                  "(it brakes only if a wheel is turning or throttle was on recently)")
    print("clutches stay engaged until the RP2040 is reset")
    return checks.result()


def run_hold(port: str, seconds: float) -> int:
    checks = Checks()
    before = require_idle(port)
    hold = before.steering_v
    print(f"holding steering at {hold:+.3f} V for {seconds:g} s; clutches engage now")
    with VehicleLink(port, send_hz=20) as link:
        link.set_command(hold, 0.0, 0.0)
        ok = checks.check(wait_for(link, lambda t: t.command_active, ACTIVE_TIMEOUT_S) is not None,
                          "firmware accepts commands (clutches engaged)")
        end = time.monotonic() + seconds
        while ok and time.monotonic() < end:
            time.sleep(1.0)
            telemetry = current(link)
            print(f"    {describe(telemetry)}", flush=True)
            if telemetry.faults:
                break
        telemetry = current(link)
        checks.check(not telemetry.faults, "no axis faults")
        checks.check(abs(telemetry.steering_v - hold) <= STEER_TOLERANCE_V,
                     f"steering held within {STEER_TOLERANCE_V:g} V")
    print("clutches stay engaged until the RP2040 is reset")
    return checks.result()


def drive_to(link: VehicleLink, target: float, seconds: float) -> protocol.Telemetry:
    link.set_command(target, 0.0, 0.0)
    end = time.monotonic() + seconds
    telemetry = current(link)
    while time.monotonic() < end:
        time.sleep(0.5)
        telemetry = current(link)
        print(f"    target {target:+6.3f} V  {describe(telemetry)}", flush=True)
        if telemetry.faults:
            break
    return telemetry


def run_steer(port: str, delta: float, seconds: float, assume_yes: bool) -> int:
    checks = Checks()
    before = require_idle(port)
    print(f"before: {describe(before)}")
    # Steering is zeroed on clutch engage (the first command after a reset),
    # so after a reset it reads uncalibrated until this sends one.
    zeroing = not before.steer_calibrated
    start = 0.0 if zeroing else before.steering_v
    target = steer_target(start, delta)
    if target is None:
        print(f"{start:+.3f} {delta:+g} V is too close to the travel limit; move the wheel")
        return 1
    if zeroing and before.steer_wrap_risk:
        print(protocol.steer_wrap_alert(before.steering_volts))
        return 1
    if zeroing:
        print("steering not zeroed yet: the clutches engage and take this position as "
              "straight ahead (0 V); point the wheels straight first")
    print(f"plan: hold {start:+.3f} V, steer to {target:+.3f} V for {seconds:g} s, "
          f"back to {start:+.3f} V for {seconds:g} s")
    if not assume_yes:
        try:
            answer = input("The steering motor will move. Hands clear, e-stop ready? [type yes] ")
        except EOFError:
            answer = ""
        if answer.strip().lower() != "yes":
            print("cancelled")
            return 1
    with VehicleLink(port, send_hz=20) as link:
        link.set_command(start, 0.0, 0.0)
        if not checks.check(wait_for(link, lambda t: t.command_active, ACTIVE_TIMEOUT_S)
                            is not None, "firmware accepts commands"):
            return checks.result()
        if zeroing:
            zeroed = wait_for(link, lambda t: t.steer_calibrated, ZERO_TIMEOUT_S)
            if not checks.check(zeroed is not None, "steering zeroed when the clutches engaged"):
                t = current(link)
                if t.steer_wrap_risk:
                    print("  " + protocol.steer_wrap_alert(t.steering_volts))
                return checks.result()
            start = zeroed.steering_v
            target = start + delta
            link.set_command(start, 0.0, 0.0)
        time.sleep(1.0)
        reached = drive_to(link, target, seconds)
        moved = reached.steering_v - start
        checks.check(not reached.faults, "no faults while steering out")
        checks.check(moved * delta > 0,
                     f"moved the commanded direction ({moved:+.3f} V); if it went the "
                     "other way, flip STEER_STEP_SIGN")
        checks.check(abs(reached.steering_v - target) <= STEER_TOLERANCE_V,
                     f"reached {target:+.3f} V within {STEER_TOLERANCE_V:g} V")
        if reached.faults:
            print("  a latched fault freezes steering until reset. 'no progress' usually means "
                  "the motor isn't coupled to the column, or STEER_STEP_SIGN is reversed")
            return checks.result()
        back = drive_to(link, start, seconds)
        checks.check(not back.faults, "no faults while steering back")
        checks.check(abs(back.steering_v - start) <= STEER_TOLERANCE_V,
                     f"returned to {start:+.3f} V within {STEER_TOLERANCE_V:g} V")
    print("commands stopped: steering holds, failsafe brakes only if moving, clutches stay engaged until reset")
    return checks.result()


def main(argv: list[str]) -> int:
    # No abbreviations: the old --delta (degrees) must not pass as --delta-v.
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--port", help="serial device (default: auto-detect the teleop board, "
                                       "else /dev/ttyACM0)")
    sub = parser.add_subparsers(dest="test", required=True)
    record = sub.add_parser("record", help="summarize sensors and RPM (listen-only)")
    record.add_argument("--seconds", type=float, default=60.0)
    sub.add_parser("link", help="commands, failsafe request, timeout failsafe")
    hold = sub.add_parser("hold", help="engage clutches and hold steering")
    hold.add_argument("--seconds", type=float, default=6.0)
    steer = sub.add_parser("steer", help="small steering move and back", allow_abbrev=False)
    steer.add_argument("--delta-v", type=float, default=STEER_DELTA_V,
                       help="steering move in sensor volts from where it is, + is left "
                            f"(default {STEER_DELTA_V:g})")
    steer.add_argument("--seconds", type=float, default=3.0, help="time at each position")
    steer.add_argument("--yes", action="store_true", help="skip the confirmation prompt")
    args = parser.parse_args(argv)
    try:
        port = default_port(args.port)
        if args.test != "record":
            port = ensure_vehicle_mode(port)
        if args.test == "record":
            return run_record(port, args.seconds)
        if args.test == "link":
            return run_link(port)
        if args.test == "hold":
            return run_hold(port, args.seconds)
        return run_steer(port, args.delta_v, args.seconds, args.yes)
    except KeyboardInterrupt:
        print("\ninterrupted: commands stopped, firmware failsafe takes over")
        return 1
    except (OSError, ValueError, RuntimeError) as error:
        print(f"error: {error}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
