#!/usr/bin/env python3
"""Show or switch the teleop board's run-time mode.

    python3 mode.py                # print the current mode
    python3 mode.py vehicle        # every safety check on; the only mode to drive in
    python3 mode.py bench          # throttle interlocks off, steering and brake open loop
    python3 mode.py calibrate      # for calibrate.py: no throttle, brake held, steering jog

There is one firmware (teleop_board.uf2) with three modes. It always starts in
vehicle mode: at power-up, after a crash or watchdog reset, and after flashing.
Switching reboots the RP2040 into the new mode, which releases both clutches;
its serial port drops and comes back within a few seconds. The firmware
refuses to switch while the vehicle may be moving (a wheel above 5 rpm, or
throttle in the last 3 s) or, in vehicle mode, while the brake is applied
(measured or target above 5%: the reboot would release it); this keeps asking
until --timeout, then says so.

Bench and calibrate modes go back to vehicle mode on their own after 30 s
with no host holding the serial port open and no gamepad on J11, once
stopped. A short gap between scripts is fine; an unplugged Pi isn't.

bench_drive.sh and calibrate.py switch modes themselves and switch back to
vehicle mode when they finish. Don't run this alongside teleop.py,
telemetry.py or bench.py; they share the serial port.
"""

from __future__ import annotations

import argparse
import sys

import protocol
from link import (MODE_SWITCH_TIMEOUT_S, TELEMETRY_WAIT_S, ModeSwitchError, default_port,
                  open_serial, set_mode, wait_telemetry)

MODES = {name: mode for mode, name in protocol.MODE_NAMES.items()}


def current_mode(port: str) -> protocol.Telemetry:
    port_serial = open_serial(port)
    try:
        telemetry = wait_telemetry(port_serial, TELEMETRY_WAIT_S)
    finally:
        port_serial.close()
    if telemetry is None:
        raise ModeSwitchError(f"no telemetry from the RP2040 on {port}: is it running the "
                              "firmware?")
    return telemetry


def main(argv: list[str]) -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("mode", nargs="?", choices=tuple(MODES),
                        help="mode to switch to (omit to print the current one)")
    parser.add_argument("--port", help="serial device (default: auto-detect the teleop board, "
                                       "else /dev/ttyACM0)")
    parser.add_argument("--timeout", type=float, default=MODE_SWITCH_TIMEOUT_S,
                        help=f"seconds to keep trying (default {MODE_SWITCH_TIMEOUT_S:g})")
    args = parser.parse_args(argv)
    try:
        port = default_port(args.port)
        if args.mode is None:
            print(f"{current_mode(port).mode_name} mode on {port}")
            return 0
        print(f"switching to {args.mode} mode...", flush=True)
        result = set_mode(port, MODES[args.mode], timeout=args.timeout)
    except KeyboardInterrupt:
        print("\ninterrupted")
        return 1
    except (OSError, ModeSwitchError) as error:
        print(f"error: {error}", file=sys.stderr)
        return 1
    if result.changed:
        print(f"{args.mode} mode on {result.port} (was {protocol.mode_name(result.previous)}; "
              "the reboot released the clutches)")
    else:
        print(f"already in {args.mode} mode on {result.port}")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
