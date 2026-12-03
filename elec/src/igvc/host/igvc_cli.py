#!/usr/bin/env python3
"""Stands in for the main controller SBC: sends drive commands to the igvc peripheral controller
over usb and shows its telemetry.

The firmware stops every motor if no drive command arrives for 200 ms, so while a command is
active this resends it every --period seconds. `stop` stops sending and lets that timeout stop
the car. The first command of a session homes steering before anything moves.

    python3 igvc_cli.py               interactive, finds the pico's port
    python3 igvc_cli.py --watch       print telemetry only, never commands anything
"""

import argparse
import sys
import threading
import time

import serial
import serial.tools.list_ports

from igvc_protocol import FrameReader, Telemetry, drive_frame, parse_telemetry

PICO_USB_VID = 0x2E8A

HELP = """commands:
  drive <steer> <speed>  set both and start sending. steer -1 (left limit) .. 1 (right limit), speed -1 .. 1
  steer <x>              set steering, start sending
  speed <x>              set drivetrain speed, start sending
  go                     start sending the current command (the first one homes steering)
  zero                   speed 0, steering 0, keep sending
  stop                   stop sending; the firmware times out, cuts the motors and needs homing again
  status                 print the latest telemetry
  watch                  print telemetry continuously until Enter
  help, quit
"""


def find_port() -> str:
    ports = [p.device for p in serial.tools.list_ports.comports() if p.vid == PICO_USB_VID]
    if not ports:
        sys.exit("no pico found over usb, pass --port")
    if len(ports) > 1:
        sys.exit(f"several picos found ({', '.join(ports)}), pass --port")
    return ports[0]


class Link:
    def __init__(self, port: str, period: float) -> None:
        self.serial = serial.Serial(port, timeout=0.05)
        self.period = period
        self.lock = threading.Lock()
        self.steering = 0.0
        self.speed = 0.0
        self.sending = False
        self.watching = False
        self.latest: Telemetry | None = None
        self.latest_at = 0.0
        self.closed = threading.Event()
        threading.Thread(target=self._read, daemon=True).start()
        threading.Thread(target=self._send, daemon=True).start()

    def _read(self) -> None:
        reader = FrameReader()
        while not self.closed.is_set():
            try:
                data = self.serial.read(256)
            except serial.SerialException as e:
                print(f"\nserial error: {e}", file=sys.stderr)
                self.closed.set()
                return
            for frame in reader.feed(data):
                telemetry = parse_telemetry(frame)
                if telemetry is None:
                    continue
                with self.lock:
                    self.latest = telemetry
                    self.latest_at = time.monotonic()
                    watching = self.watching
                if watching:
                    print(f"\r{telemetry}", end="", flush=True)

    def _send(self) -> None:
        while not self.closed.is_set():
            with self.lock:
                frame = drive_frame(self.steering, self.speed) if self.sending else None
            if frame is not None:
                try:
                    self.serial.write(frame)
                except serial.SerialException as e:
                    print(f"\nserial error: {e}", file=sys.stderr)
                    self.closed.set()
                    return
            time.sleep(self.period)

    def set(self, steering: float | None = None, speed: float | None = None, sending: bool = True) -> None:
        with self.lock:
            if steering is not None:
                self.steering = max(-1.0, min(1.0, steering))
            if speed is not None:
                self.speed = max(-1.0, min(1.0, speed))
            self.sending = sending

    def describe(self) -> str:
        with self.lock:
            state = "sending" if self.sending else "not sending"
            return f"command: steer {self.steering:+.2f} speed {self.speed:+.2f} ({state})"

    def status(self) -> str:
        with self.lock:
            if self.latest is None:
                return "no telemetry yet"
            age = time.monotonic() - self.latest_at
            return f"{self.latest}  ({age * 1000:.0f} ms ago)"

    def close(self) -> None:
        self.set(sending=False)
        self.closed.set()
        self.serial.close()


def watch(link: Link) -> None:
    with link.lock:
        link.watching = True
    try:
        input()
    finally:
        with link.lock:
            link.watching = False


def run_command(link: Link, words: list[str]) -> bool:
    """Returns False to quit."""
    cmd, args = words[0], [float(a) for a in words[1:]]
    if cmd in ("quit", "exit", "q"):
        return False
    if cmd == "drive" and len(args) == 2:
        link.set(steering=args[0], speed=args[1])
    elif cmd == "steer" and len(args) == 1:
        link.set(steering=args[0])
    elif cmd == "speed" and len(args) == 1:
        link.set(speed=args[0])
    elif cmd == "go" and not args:
        link.set()
    elif cmd == "zero" and not args:
        link.set(steering=0.0, speed=0.0)
    elif cmd == "stop" and not args:
        link.set(speed=0.0, sending=False)
    elif cmd == "status" and not args:
        print(link.status())
        return True
    elif cmd == "watch" and not args:
        print("(Enter to stop)")
        watch(link)
        return True
    elif cmd == "help":
        print(HELP)
        return True
    else:
        print("unknown command or wrong arguments, try help")
        return True
    print(link.describe())
    return True


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--port", help="serial port, found automatically if there's one pico")
    parser.add_argument("--period", type=float, default=0.05, help="seconds between resent commands (default 0.05)")
    parser.add_argument("--watch", action="store_true", help="only print telemetry")
    opts = parser.parse_args()
    if opts.period >= 0.2:
        sys.exit("--period must be under the firmware's 200 ms command timeout")

    link = Link(opts.port or find_port(), opts.period)
    print(f"connected to {link.serial.port}")
    try:
        if opts.watch:
            print("(Enter or Ctrl-C to stop)")
            watch(link)
            return
        print(HELP)
        while not link.closed.is_set():
            words = input("igvc> ").split()
            if not words:
                continue
            try:
                if not run_command(link, words):
                    break
            except ValueError:
                print("arguments must be numbers")
    except (KeyboardInterrupt, EOFError):
        print()
    finally:
        link.close()


if __name__ == "__main__":
    main()
