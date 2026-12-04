#!/usr/bin/env python3
"""Stands in for the main controller SBC: sends drive commands to the igvc peripheral controller
over usb and shows its telemetry.

Steering is open loop: `left`/`right` send one relative step command, which is never resent.
The drivetrain coasts if no command arrives for 200 ms, so while sending, this resends the speed
every --period seconds. `stop` sends X (stops the drivetrain and steering) and stops sending.

    python3 igvc_cli.py               interactive, finds the pico's port
    python3 igvc_cli.py --keys        drive with WASD right away
    python3 igvc_cli.py --watch       print telemetry only, never commands anything
"""

import argparse
import sys
import threading
import time

import serial
import serial.tools.list_ports

from igvc_keys import CTRL_C, ESC, RELEASE, HeldKeys, Terminal
from igvc_protocol import STOP_LINE, LineReader, Telemetry, drive_line, parse_telemetry, steer_line

PICO_USB_VID = 0x2E8A

HELP = """commands:
  speed <x>     set drivetrain speed -1 .. 1 and start sending it
  left <n>      turn steering left by n stepper pulses (sent once)
  right <n>     turn steering right by n stepper pulses (sent once)
  steps <n>     turn steering by n pulses, positive right, negative left (sent once)
  go            start sending the current speed
  zero          speed 0, keep sending
  stop          send X: drivetrain coasts, steering stops and disables; stop sending
  status        print the latest telemetry
  watch         print telemetry continuously until Enter
  keys [n]      drive with the keyboard (WASD), n steering pulses per A/D press (default --steer-step)
  help, quit
"""

KEYS_HELP = """keyboard drive:  hold W forward, hold S backward; the wheels stop when you let go
                 A left  D right (one --steer-step per press, hold to repeat)
                 E faster  Q slower   Esc or X: stop the car and leave
"""

SPEED_STEP = 0.05
START_SPEED = 0.10  # the BLD-510B doesn't turn under about 0.06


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
        self.write_lock = threading.Lock()
        self.commanded = False  # anything sent yet; --watch never sends
        self.speed = 0.0
        self.sending = False
        self.watching = False
        self.latest: Telemetry | None = None
        self.latest_at = 0.0
        self.closed = threading.Event()
        threading.Thread(target=self._read, daemon=True).start()
        threading.Thread(target=self._send, daemon=True).start()

    def _read(self) -> None:
        reader = LineReader()
        while not self.closed.is_set():
            try:
                data = self.serial.read(256)
            except serial.SerialException as e:
                print(f"\nserial error: {e}", file=sys.stderr)
                self.closed.set()
                return
            for line in reader.feed(data):
                telemetry = parse_telemetry(line)
                if telemetry is None:
                    if line.startswith("E "):
                        print(f"\nfirmware rejected: {line[2:]}", file=sys.stderr)
                    continue
                with self.lock:
                    self.latest = telemetry
                    self.latest_at = time.monotonic()
                    watching = self.watching
                if watching:
                    print(f"\r{telemetry}", end="", flush=True)

    def write(self, line: bytes) -> None:
        with self.write_lock:
            try:
                self.serial.write(line)
            except serial.SerialException as e:
                print(f"\nserial error: {e}", file=sys.stderr)
                self.closed.set()

    def _send(self) -> None:
        while not self.closed.is_set():
            with self.lock:
                line = drive_line(self.speed) if self.sending else None
            if line is not None:
                self.write(line)
            time.sleep(self.period)

    def set(self, speed: float | None = None, sending: bool = True) -> None:
        with self.lock:
            if speed is not None:
                self.speed = max(-1.0, min(1.0, speed))
            self.sending = sending
            self.commanded |= sending

    def steer(self, steps: int) -> None:
        with self.lock:
            self.commanded = True
        self.write(steer_line(steps))

    def stop(self) -> None:
        self.set(speed=0.0, sending=False)
        self.write(STOP_LINE)

    def describe(self) -> str:
        with self.lock:
            state = "sending" if self.sending else "not sending"
            return f"command: speed {self.speed:+.2f} ({state})"

    def status(self) -> str:
        with self.lock:
            if self.latest is None:
                return "no telemetry yet"
            age = time.monotonic() - self.latest_at
            return f"{self.latest}  ({age * 1000:.0f} ms ago)"

    def close(self) -> None:
        if self.commanded and not self.closed.is_set():
            self.stop()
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


def keys_mode(link: Link, steer_step: int, repeat_delay: float) -> None:
    """WASD driving: the car drives only while W or S is held."""
    if not sys.stdin.isatty():
        print("keys mode needs a terminal")
        return
    print(KEYS_HELP)
    level = START_SPEED  # magnitude E/Q adjust
    direction = 0  # 1 forward, -1 backward, 0 stopped
    steered = 0  # pulses commanded in this mode, positive right
    link.set(speed=0.0)
    next_print = 0.0
    try:
        with Terminal() as term:
            held = HeldKeys(term.release_events, first_repeat_s=repeat_delay)
            print("key releases: " + ("reported by the terminal" if term.release_events
                                      else f"guessed, a tap drives for up to {repeat_delay:.1f} s"))
            while not link.closed.is_set():
                now = time.monotonic()
                for key, kind in term.read(0.02):
                    if kind != RELEASE and key in (ESC, CTRL_C, "x"):
                        return
                    held.event(key, kind, now)
                    if kind == RELEASE:
                        continue
                    if key == "e":
                        level = min(1.0, round(level + SPEED_STEP, 2))
                    elif key == "q":
                        level = max(0.0, round(level - SPEED_STEP, 2))
                    elif key in ("a", "d"):
                        steps = steer_step if key == "d" else -steer_step
                        link.steer(steps)
                        steered += steps
                down = held.held(time.monotonic())
                forward, backward = "w" in down, "s" in down
                direction = 1 if forward and not backward else -1 if backward and not forward else 0
                link.set(speed=direction * level)

                if now >= next_print:
                    next_print = now + 0.1
                    with link.lock:
                        latest = link.latest
                    drive = {1: "FWD ", -1: "BACK", 0: "STOP"}[direction]
                    side = "right" if steered > 0 else "left" if steered < 0 else "center"
                    board = (
                        f"board pos {latest.position:+6d} left {latest.remaining:+5d}"
                        f" link {'on ' if latest.commands_arriving else 'off'}"
                        if latest
                        else "no telemetry"
                    )
                    print(f"\r{drive} speed {direction * level:+.2f} (level {level:.2f})"
                          f"  steer {steered:+6d} pulses ({side})  |  {board}   ", end="", flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        link.stop()
        print("\nstopped, left keys mode")


def run_command(link: Link, words: list[str], steer_step: int, repeat_delay: float) -> bool:
    """Returns False to quit."""
    cmd, args = words[0], words[1:]
    if cmd in ("quit", "exit", "q"):
        return False
    if cmd == "speed" and len(args) == 1:
        link.set(speed=float(args[0]))
    elif cmd in ("left", "right", "steps") and len(args) == 1:
        steps = int(args[0])
        if cmd == "left":
            steps = -abs(steps)
        elif cmd == "right":
            steps = abs(steps)
        link.steer(steps)
        print(f"steering {'right' if steps >= 0 else 'left'} {abs(steps)} pulses")
        return True
    elif cmd == "go" and not args:
        link.set()
    elif cmd == "zero" and not args:
        link.set(speed=0.0)
    elif cmd == "stop" and not args:
        link.stop()
    elif cmd == "status" and not args:
        print(link.status())
        return True
    elif cmd == "watch" and not args:
        print("(Enter to stop)")
        watch(link)
        return True
    elif cmd == "keys" and len(args) <= 1:
        step = int(args[0]) if args else steer_step
        if step <= 0:
            print("step count must be positive")
            return True
        keys_mode(link, step, repeat_delay)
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
    parser.add_argument("--keys", action="store_true", help="start in keyboard drive mode")
    parser.add_argument("--steer-step", type=int, default=50, help="steering pulses per A/D press (default 50)")
    parser.add_argument("--repeat-delay", type=float, default=0.6,
                        help="keys mode in terminals that can't report key releases: seconds a key counts as"
                        " held before its auto-repeat starts; just over the keyboard's repeat delay (default 0.6)")
    opts = parser.parse_args()
    if opts.steer_step <= 0:
        sys.exit("--steer-step must be positive")
    if opts.period >= 0.2:
        sys.exit("--period must be under the firmware's 200 ms command timeout")

    link = Link(opts.port or find_port(), opts.period)
    print(f"connected to {link.serial.port}")
    try:
        if opts.watch:
            print("(Enter or Ctrl-C to stop)")
            watch(link)
            return
        if opts.keys:
            keys_mode(link, opts.steer_step, opts.repeat_delay)
            return
        print(HELP)
        while not link.closed.is_set():
            words = input("igvc> ").split()
            if not words:
                continue
            try:
                if not run_command(link, words, opts.steer_step, opts.repeat_delay):
                    break
            except ValueError:
                print("bad number (step counts must be whole numbers)")
    except (KeyboardInterrupt, EOFError):
        print()
    finally:
        link.close()


if __name__ == "__main__":
    main()
