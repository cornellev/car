"""Serial link to the RP2040: streams commands and collects telemetry, and
switches the firmware's run-time mode (set_mode)."""

from __future__ import annotations

import contextlib
import threading
import time
from dataclasses import dataclass
from typing import Callable, Iterator, Optional

import serial
from serial.tools import list_ports

import protocol

RPI_USB_VID = 0x2E8A  # Raspberry Pi (RP2040 pico_stdio_usb)
# The teleop board's USB product string. Other RP2040 boards on the car (the
# merceves board) share the vendor ID but report "Pico". udev's
# /dev/serial/by-id names spell it with underscores:
# usb-Raspberry_Pi_CEV_Teleop_Board_<serial>-if00.
TELEOP_USB_PRODUCT = "CEV Teleop Board"
DEFAULT_PORT = "/dev/ttyACM0"  # if nothing is found
# Never 1200: opening the port at 1200 baud reboots the RP2040 into BOOTSEL.
BAUD = 115200

# The firmware times out 500 ms after the last DRIVE or FAILSAFE message.
MIN_SEND_HZ = 5.0

# Mode switching. The board reboots into the new mode, so its USB serial port
# disappears and comes back (about 1-3 s). The timeout also covers the
# firmware refusing for 3 s after throttle was last on: MODE is resent until then.
MODE_SWITCH_TIMEOUT_S = 10.0
MODE_RESEND_S = 0.5
TELEMETRY_WAIT_S = 2.0   # an open port with the firmware running has telemetry by then
REOPEN_RETRY_S = 0.2


class PortError(OSError):
    """find_port() can't tell which serial port is the teleop board."""


def _is_teleop_board(port) -> bool:
    product = (getattr(port, "product", None) or "").replace("_", " ").strip()
    return product.casefold() == TELEOP_USB_PRODUCT.casefold()


def find_port(ports=None) -> Optional[str]:
    """The teleop board's serial device: the port whose USB product is
    TELEOP_USB_PRODUCT, else the only Raspberry Pi (RP2040) port not named
    "Pico" (the merceves board), else None.
    Raises PortError rather than guess between several (pass --port).
    ports: list_ports.comports() by default."""
    ports = list(list_ports.comports() if ports is None else ports)
    boards = [port for port in ports if _is_teleop_board(port)]
    if len(boards) > 1:
        raise PortError(f"several {TELEOP_USB_PRODUCT}s found ("
                        f"{', '.join(port.device for port in boards)}); pick one with --port")
    if boards:
        return boards[0].device
    # Skips ports that name themselves "Pico": the merceves board is one, and so is
    # teleop firmware too old for this protocol. Windows reports no product at all,
    # so an unnamed port is still taken if it's the only one.
    rp2040 = [port for port in ports if port.vid == RPI_USB_VID
              and (port.product or "").strip().lower() != "pico"]
    if len(rp2040) > 1:
        raise PortError(f"no port reports the USB product \"{TELEOP_USB_PRODUCT}\" and "
                        f"several RP2040 ports are listed ("
                        + ", ".join(f"{port.device} \"{port.product or '?'}\"" for port in rp2040)
                        + "); pick one with --port (old firmware? reflash it)")
    return rp2040[0].device if rp2040 else None


def default_port(port: Optional[str] = None) -> str:
    """port if given, else find_port(), else DEFAULT_PORT. PortError if
    several boards could be it."""
    return port or find_port() or DEFAULT_PORT


def _new_serial(port: str) -> serial.Serial:
    """A closed serial.Serial set up for the RP2040; call open() on it."""
    port_serial = serial.Serial()
    port_serial.port = port
    port_serial.baudrate = BAUD
    port_serial.timeout = 0.05
    port_serial.write_timeout = 0.2
    port_serial.dtr = True  # firmware only sends telemetry while DTR is set
    return port_serial


def open_serial(port: str) -> serial.Serial:
    port_serial = _new_serial(port)
    port_serial.open()
    return port_serial


@dataclass
class LinkStats:
    commands_sent: int = 0
    failsafe_sent: int = 0
    clutch_sent: int = 0
    good_frames: int = 0
    bad_frames: int = 0      # didn't COBS-decode, or too long (line noise, v3 firmware)
    ignored_frames: int = 0  # decoded, but not protocol-version telemetry of the right length


class VehicleLink:
    def __init__(self, port: str, send_hz: float = 20.0,
                 send_commands: bool = True) -> None:
        if send_hz < MIN_SEND_HZ:
            raise ValueError(f"send rate must be at least {MIN_SEND_HZ} Hz "
                             "(firmware drops commands older than 500 ms)")
        self._serial = _new_serial(port)
        self._period = 1.0 / send_hz
        self._send_commands = send_commands

        self._lock = threading.Lock()
        self._steering_v = 0.0
        self._speed_mph = 0.0
        self._brake_percent = 0.0
        self._brake_min = 0.0
        self._failsafe_reason: Optional[int] = None
        self._clutches: Optional[bool] = None
        self._trim_steps: list[float] = []
        self._telemetry: Optional[protocol.Telemetry] = None
        self._telemetry_time = 0.0
        self._parser = protocol.FrameParser()
        self.stats = LinkStats()

        self._stop = threading.Event()
        self._threads: list[threading.Thread] = []
        self.error: Optional[BaseException] = None

    def __enter__(self) -> "VehicleLink":
        self.open()
        return self

    def __exit__(self, *exc) -> None:
        self.close()

    def open(self) -> None:
        self._serial.open()
        self._serial.reset_input_buffer()
        self._threads = [threading.Thread(target=self._read_loop, daemon=True)]
        if self._send_commands:
            self._threads.append(threading.Thread(target=self._send_loop, daemon=True))
        for thread in self._threads:
            thread.start()

    def close(self) -> None:
        self._stop.set()
        for thread in self._threads:
            thread.join(timeout=1.0)
        if self._send_commands and self._serial.is_open:
            # Final frames: stay in failsafe if requested, else zero speed.
            self.set_speed_zero()
            try:
                for _ in range(3):
                    self._write_next()
            except serial.SerialException:
                pass
        self._serial.close()

    def set_command(self, steering_v: float, speed_mph: float,
                    brake_percent: float, signed_brake: bool = False) -> None:
        """Streams this command (steering in sensor volts from straight ahead,
        + = left; speed and brake in operator units, which
        protocol.encode_command converts to m/s and a brake fraction); also
        ends any failsafe request. signed_brake (bench mode only) lets
        brake_percent go to -100: a motor rate toward released."""
        with self._lock:
            self._steering_v = steering_v
            self._speed_mph = speed_mph
            self._brake_percent = brake_percent
            self._brake_min = -protocol.BRAKE_MAX_PERCENT if signed_brake else 0.0
            self._failsafe_reason = None

    def request_failsafe(self, reason: int) -> None:
        """Streams failsafe messages instead of commands: the firmware cuts
        throttle, holds steering and ramps the brake, as on a comms timeout."""
        with self._lock:
            self._failsafe_reason = reason

    def set_clutches(self, engaged: Optional[bool]) -> None:
        """Bench and calibrate modes only: also stream a clutch message
        (engage or release) after each command. None stops sending them."""
        with self._lock:
            self._clutches = engaged

    def send_steer_trim(self, step_v: float) -> None:
        """Sends one steering trim step, in volts (+ = left), with the next command."""
        with self._lock:
            self._trim_steps.append(step_v)

    def set_speed_zero(self) -> None:
        with self._lock:
            self._speed_mph = 0.0

    def latest_telemetry(self) -> tuple[Optional[protocol.Telemetry], float]:
        """Returns the newest telemetry and its age in seconds (inf if none).
        Each received frame is a new Telemetry object, so callers spot a new
        frame with `is not`."""
        with self._lock:
            if self._telemetry is None:
                return None, float("inf")
            return self._telemetry, time.monotonic() - self._telemetry_time

    def waiting_hint(self) -> str:
        """Why there may be no telemetry, for "waiting for telemetry" lines."""
        if self.stats.bad_frames or self.stats.ignored_frames:
            return (f"data arrives but none is protocol {protocol.VERSION} telemetry: firmware older "
                    "than this script? reflash it")
        return "is the RP2040 running the firmware?"

    def _write_next(self) -> None:
        with self._lock:
            if self._failsafe_reason is not None:
                frame = protocol.encode_failsafe(self._failsafe_reason)
                self.stats.failsafe_sent += 1
            else:
                frame = protocol.encode_command(self._steering_v, self._speed_mph,
                                                self._brake_percent, brake_min=self._brake_min)
                self.stats.commands_sent += 1
            if self._clutches is not None:
                frame += protocol.encode_clutch(self._clutches)
                self.stats.clutch_sent += 1
            for step in self._trim_steps:
                frame += protocol.encode_steer_trim(step)
            self._trim_steps.clear()
        self._serial.write(frame)

    def _send_loop(self) -> None:
        next_send = time.monotonic()
        try:
            while not self._stop.is_set():
                self._write_next()
                next_send += self._period
                delay = next_send - time.monotonic()
                if delay > 0:
                    self._stop.wait(delay)
                else:
                    next_send = time.monotonic()
        except (serial.SerialException, OSError) as error:
            self.error = error
            self._stop.set()

    def _read_loop(self) -> None:
        try:
            while not self._stop.is_set():
                data = self._serial.read(self._serial.in_waiting or 1)
                if not data:
                    continue
                for frame in self._parser.feed(data):
                    telemetry = None
                    if frame.type == protocol.TYPE_TELEMETRY:
                        try:  # wrong length or protocol version: ignored
                            telemetry = protocol.Telemetry.from_payload(frame.payload)
                        except ValueError:
                            pass
                    if telemetry is None:
                        self.stats.ignored_frames += 1
                        continue
                    with self._lock:
                        self._telemetry = telemetry
                        self._telemetry_time = time.monotonic()
                self.stats.good_frames = self._parser.good_frames
                self.stats.bad_frames = self._parser.bad_frames
        except (serial.SerialException, OSError) as error:
            self.error = error
            self._stop.set()


# ---- mode switching ------------------------------------------------------

class ModeSwitchError(RuntimeError):
    """The board didn't end up in the requested mode."""


@dataclass(frozen=True)
class ModeSwitch:
    port: str                     # where the board is now (it can move on re-enumeration)
    telemetry: protocol.Telemetry  # first telemetry in the requested mode
    previous: int                 # MODE_* before the switch

    @property
    def changed(self) -> bool:
        return self.previous != self.telemetry.mode


def _read_telemetry(port_serial, parser: protocol.FrameParser) -> Optional[protocol.Telemetry]:
    """One read: the newest valid telemetry in it, or None. Lets the port's
    SerialException/OSError through (the board went away)."""
    data = port_serial.read(port_serial.in_waiting or 1)
    newest = None
    for frame in parser.feed(data):
        if frame.type == protocol.TYPE_TELEMETRY:
            try:
                newest = protocol.Telemetry.from_payload(frame.payload)
            except ValueError:
                pass
    return newest


def wait_telemetry(port_serial, seconds: float) -> Optional[protocol.Telemetry]:
    """The first valid telemetry on an open port within seconds, or None."""
    parser = protocol.FrameParser()
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        telemetry = _read_telemetry(port_serial, parser)
        if telemetry is not None:
            return telemetry
    return None


def _close_quietly(port_serial) -> None:
    try:
        port_serial.close()
    except (serial.SerialException, OSError):
        pass


def _refused(latest: protocol.Telemetry, age: float, mode: int, timeout: float) -> str:
    wanted = protocol.mode_name(mode)
    if age > 1.0:
        return (f"the RP2040 stopped responding after the request for {wanted} mode, but its "
                f"serial port didn't drop; reset or power-cycle it (it then starts in "
                "vehicle mode)")
    rpm = max(latest.rpm_front_left, latest.rpm_front_right, latest.rpm_back_left,
              latest.rpm_back_right)
    if rpm > protocol.MODE_SWITCH_MAX_RPM:
        why = f"a wheel is turning ({rpm:.0f} rpm)"
    elif latest.throttle_fraction > 0.0:
        why = f"the throttle is on ({latest.throttle_percent:.0f}%)"
    elif (latest.vehicle_mode
          and latest.brake_fraction > protocol.MODE_SWITCH_MAX_BRAKE_FRACTION):
        # Vehicle mode only: bench mode's brake reading isn't calibrated.
        why = (f"the brake is applied ({latest.brake_percent:.0f}%, above "
               f"{protocol.MODE_SWITCH_MAX_BRAKE_FRACTION * 100:g}%); the reboot would "
               "release it")
    else:
        why = ("the vehicle may be moving or held by the brake (a wheel above "
               f"{protocol.MODE_SWITCH_MAX_RPM:g} rpm, throttle in the last 3 s, or a "
               f"brake target above {protocol.MODE_SWITCH_MAX_BRAKE_FRACTION * 100:g}%)")
    return (f"the board refused {wanted} mode for {timeout:g} s and is still in "
            f"{latest.mode_name} mode: {why}")


def set_mode(port: str, mode: int, timeout: float = MODE_SWITCH_TIMEOUT_S,
             open_port: Callable[[str], object] = open_serial,
             find: Callable[[], Optional[str]] = find_port) -> ModeSwitch:
    """Puts the board in mode (protocol.MODE_*) and returns once its telemetry
    shows it. Returns at once if it's already there. Otherwise sends MODE
    (again every MODE_RESEND_S while the board still answers in the old mode),
    waits for the port to drop as the board reboots, then reopens it (or the
    RP2040 port find() reports, if the path changed) and checks the new mode.

    Raises ModeSwitchError if the board refuses until the timeout (the
    vehicle may be moving, or in vehicle mode the brake is applied), comes back in another mode, or doesn't come back;
    and the port's SerialException (an OSError) if it can't be opened at all.
    Don't run it while another program has the port open."""
    protocol.encode_mode(mode)  # ValueError for a mode that doesn't exist
    wanted = protocol.mode_name(mode)
    deadline = time.monotonic() + timeout
    port_serial = open_port(port)
    try:
        latest = wait_telemetry(port_serial, min(TELEMETRY_WAIT_S, timeout))
        if latest is None:
            raise ModeSwitchError(f"no telemetry from the RP2040 on {port}: is it running "
                                  "the firmware?")
        previous = latest.mode
        if latest.mode == mode:
            return ModeSwitch(port, latest, previous)
        latest_time = time.monotonic()
        parser = protocol.FrameParser()
        next_send = 0.0
        while True:
            now = time.monotonic()
            if now >= deadline:
                raise ModeSwitchError(_refused(latest, now - latest_time, mode, timeout))
            try:
                if now >= next_send:
                    # A leading 0x00 ends any partial frame on the board's side.
                    port_serial.write(b"\x00" + protocol.encode_mode(mode))
                    next_send = now + MODE_RESEND_S
                telemetry = _read_telemetry(port_serial, parser)
            except (serial.SerialException, OSError):
                break  # the port dropped: the board is rebooting into the new mode
            if telemetry is not None:
                latest, latest_time = telemetry, time.monotonic()
                if telemetry.mode == mode:
                    return ModeSwitch(port, telemetry, previous)
    finally:
        _close_quietly(port_serial)

    # Rebooting: retry the same path (it usually comes back unchanged) and
    # whatever RP2040 port is listed, until the board answers.
    while time.monotonic() < deadline:
        try:
            found = find()
        except PortError:
            found = None  # several candidates: keep to the path it had
        for candidate in dict.fromkeys(p for p in (port, found) if p):
            try:
                port_serial = open_port(candidate)
            except (serial.SerialException, OSError):
                continue
            try:
                telemetry = wait_telemetry(
                    port_serial, max(0.0, min(TELEMETRY_WAIT_S, deadline - time.monotonic())))
            except (serial.SerialException, OSError):
                telemetry = None  # opened while it was still going away
            finally:
                _close_quietly(port_serial)
            if telemetry is None:
                continue
            if telemetry.mode != mode:
                raise ModeSwitchError(f"the board rebooted but came back in "
                                      f"{telemetry.mode_name} mode, not {wanted}")
            return ModeSwitch(candidate, telemetry, previous)
        time.sleep(REOPEN_RETRY_S)
    raise ModeSwitchError(f"the RP2040 rebooted for {wanted} mode but didn't come back on "
                          f"{port} within {timeout:g} s; check the USB cable, or "
                          "power-cycle it (it then starts in vehicle mode)")


@contextlib.contextmanager
def temporary_mode(port: str, mode: int, restore: int = protocol.MODE_VEHICLE,
                   report: Callable[[str], None] = print,
                   switch: Callable[..., ModeSwitch] = set_mode) -> Iterator[ModeSwitch]:
    """Switches to mode for the with block, then back to restore (vehicle
    mode) however the block ends, Ctrl+C included. A failed switch back is
    reported, not raised: a power cycle also returns the board to vehicle mode."""
    result = switch(port, mode)
    if result.changed:
        report(f"switched the board from {protocol.mode_name(result.previous)} to "
               f"{protocol.mode_name(mode)} mode")
    try:
        yield result
    finally:
        try:
            back = switch(result.port, restore)
            if back.changed:
                report(f"switched the board back to {protocol.mode_name(restore)} mode")
        except (ModeSwitchError, OSError) as error:
            report(f"COULDN'T SWITCH BACK TO {protocol.mode_name(restore).upper()} MODE: "
                   f"{error}\n  run: python3 mode.py {protocol.mode_name(restore)}  "
                   "(or power-cycle the board: it always starts in vehicle mode)")
