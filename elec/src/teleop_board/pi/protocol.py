"""USB CDC framing shared with the teleop board firmware (protocol version 6).

Mirrors ../src/protocol.c and make_telemetry() in ../main.c. Every frame is
COBS-encoded and ends in one 0x00 byte; decoded it is [type u8][payload].
Multi-byte fields are little-endian, floats IEEE-754 f32. There is no
checksum, sequence number or header: USB checks each packet, and each type
has a fixed payload length, so a frame of the wrong length is ignored.

    type  direction     payload
    1     host->board   DRIVE: f32 steering V (+ = left), f32 speed m/s (>= 0),
                        f32 brake 0..1 of full (bench mode: -1..1 motor rate)
    2     board->host   TELEMETRY, 20 Hz, 48 bytes (Telemetry.from_payload)
    3     host->board   FAILSAFE: u8 reason
    4     host->board   CLUTCH: u8 0 release / 1 engage (bench and calibrate modes)
    5     host->board   STEER_TRIM: f32 step in volts, + = left
    6     host->board   MODE: u8 MODE_*; the board reboots into it (link.set_mode)

There is one firmware with three run-time modes (MODE_*). It always boots in
vehicle mode; a MODE message reboots it into another, so its USB serial port
drops and comes back. Telemetry byte 46 reports the current mode.

Steering on the wire (DRIVE target, STEER_TRIM step, telemetry offset 0) is in
volts of the steering sensor away from its straight-ahead reading, + = a left
turn: not road-wheel degrees. Straight ahead is the reading when the clutches
engaged, and the travel is +/-STEER_LIMIT_V of it.

The operator side of this package thinks in mph and percent; encode_command()
converts to the wire's SI units, and Telemetry keeps SI fields with mph,
percent and rpm properties for display.
"""

from __future__ import annotations

import math
import struct
from dataclasses import dataclass
from typing import Iterator, Optional

VERSION = 6  # PROTO_VERSION, reported in telemetry (5: modes; 6: steering in volts)
TYPE_DRIVE = 1
TYPE_TELEMETRY = 2
TYPE_FAILSAFE = 3
TYPE_CLUTCH = 4  # bench and calibrate modes only; vehicle mode ignores it
TYPE_STEER_TRIM = 5  # shifts straight ahead by a step in volts
TYPE_MODE = 6  # reboot into a mode (src/mode.h), only while stopped

# Failsafe message reasons (informational; the firmware brakes the same way).
FAILSAFE_REASON_CONTROLLER_LOST = 1

# Payload bytes after the type byte (PROTO_*_PAYLOAD).
DRIVE_PAYLOAD = 12
FAILSAFE_PAYLOAD = 1
CLUTCH_PAYLOAD = 1
STEER_TRIM_PAYLOAD = 4
MODE_PAYLOAD = 1
TELEMETRY_PAYLOAD = 48
MAX_PAYLOAD = TELEMETRY_PAYLOAD


def cobs_max_encoded(length: int) -> int:
    """Worst-case COBS size of length bytes, without the trailing 0x00 (PROTO_COBS_MAX)."""
    return length + length // 254 + 1


# Longest encoded frame with its 0x00 (PROTO_MAX_ENCODED). The firmware drops
# longer runs between 0x00 bytes; so does FrameParser.
MAX_ENCODED = cobs_max_encoded(1 + MAX_PAYLOAD) + 1

MPH_TO_MPS = 0.44704

# Run-time modes (MODE_* in src/mode.h), reported in telemetry byte 46.
MODE_VEHICLE = 0    # every safety check on; the only mode to drive in. Boots in it.
MODE_BENCH = 1      # throttle interlocks off, steering and brake open loop
MODE_CALIBRATE = 2  # for calibrate.py: no throttle, brake held, steering jog
MODE_UNKNOWN = -1
MODE_NAMES = {MODE_VEHICLE: "vehicle", MODE_BENCH: "bench", MODE_CALIBRATE: "calibrate"}
# The firmware refuses a MODE message while a wheel turns faster than this, or
# within 3 s of throttle (FAILSAFE_MOVING_RPM and the throttle hold-off), or
# in vehicle mode while the brake (measured or target) is above
# MODE_SWITCH_MAX_BRAKE_FRACTION: the reboot releases the brake.
MODE_SWITCH_MAX_RPM = 5.0
MODE_SWITCH_MAX_BRAKE_FRACTION = 0.05


def mode_name(mode: int) -> str:
    """'vehicle', 'bench' or 'calibrate'; 'unknown (n)' for anything else."""
    return MODE_NAMES.get(mode, f"unknown ({mode})")

STATUS_COMMAND_ACTIVE = 0x0001
STATUS_STEER_SENSOR_OK = 0x0002
STATUS_BRAKE_SENSOR_OK = 0x0004
STATUS_STEER_AT_LIMIT = 0x0008
STATUS_BRAKE_AT_LIMIT = 0x0010       # 0%/100%, or the high-watermark filter stopped the push
STATUS_FAILSAFE_BRAKING = 0x0020
# Latched in the firmware until reset; the faulted axis holds still.
AXIS_FAULTS = {
    0x0040: "steering overtravel",
    0x0080: "steering no progress",
    0x0100: "brake overtravel",
    0x0200: "brake no progress",
}
STATUS_STEER_UNCALIBRATED = 0x0400
STATUS_BRAKE_UNCALIBRATED = 0x0800   # vehicle: before the first command or scale failed; always set on bench
STATUS_HOST_LINK_ACTIVE = 0x1000     # any valid message within the timeout
STATUS_FAILSAFE_REQUESTED = 0x2000   # latest message was a failsafe request
STATUS_BENCH_MODE = 0x4000           # bench mode: throttle interlocks off, steering and brake open loop
STATUS_CLUTCHES_ENGAGED = 0x8000     # clutch outputs driven to engage

# Mirror of config.h's STEER_SENSOR_V_PER_DEG (signed: sensor volts per
# degree of left turn). Nothing on the wire uses it; calibrate.py takes its
# size as the default and writes the measured sign back here and to config.h.
STEER_SENSOR_V_PER_DEG = -0.006715
# Steering window: volts either side of the straight-ahead reading
# (STEER_LIMIT_V). The firmware clamps the DRIVE steering target to
# +/-STEER_LIMIT_V; the client clamps too so the UI shows what the vehicle
# will actually do.
STEER_LIMIT_V = 0.7
# The firmware only zeroes steering while straight ahead reads in this range,
# so the window can't reach the sensor's wrap-around (STEER_ZERO_V_MIN/MAX).
STEER_SENSOR_FAULT_V_MIN = 0.1
STEER_SENSOR_FAULT_V_MAX = 3.2
STEER_WRAP_MARGIN_V = 0.0
STEER_ZERO_V_MIN = STEER_SENSOR_FAULT_V_MIN + STEER_LIMIT_V + STEER_WRAP_MARGIN_V
STEER_ZERO_V_MAX = STEER_SENSOR_FAULT_V_MAX - STEER_LIMIT_V - STEER_WRAP_MARGIN_V


def steer_wrap_alert(steering_volts: float) -> str:
    return (f"STEERING WON'T ZERO HERE: the sensor reads {steering_volts:.3f} V, and straight "
            f"ahead must read {STEER_ZERO_V_MIN:.2f}..{STEER_ZERO_V_MAX:.2f} V so the "
            f"+/-{STEER_LIMIT_V:g} V window can't wrap around. Move the motor (clutch "
            "released, bench drive) and engage again.")
# The firmware caps the total steering trim at this many volts either way
# (10 of its old "degrees" x 0.006715 V).
STEER_TRIM_MAX_V = 0.067
SPEED_MAX_MPH = 10.0
BRAKE_MAX_PERCENT = 100.0


def cobs_encode(data: bytes) -> bytes:
    """Standard COBS, byte for byte the firmware's cobs_encode(); no trailing 0x00."""
    out = bytearray(b"\x00")
    code_at, code = 0, 1
    for byte in data:
        if byte:
            out.append(byte)
            code += 1
        if byte == 0 or code == 0xFF:
            out[code_at] = code
            code_at = len(out)
            out.append(0)
            code = 1
    out[code_at] = code
    return bytes(out)


def cobs_decode(data: bytes, max_length: int = 1 + MAX_PAYLOAD) -> Optional[bytes]:
    """One frame without its 0x00, decoded as the firmware's cobs_decode() does.
    None if it's malformed or decodes to more than max_length bytes."""
    out = bytearray()
    read, length = 0, len(data)
    while read < length:
        code = data[read]
        read += 1
        if code == 0 or read + code - 1 > length:
            return None
        for _ in range(code - 1):
            if data[read] == 0:
                return None
            out.append(data[read])
            read += 1
        if code < 0xFF and read < length:
            out.append(0)
        if len(out) > max_length:
            return None
    return bytes(out)


def encode_frame(frame_type: int, payload: bytes) -> bytes:
    """[type][payload], COBS-encoded, with the trailing 0x00."""
    if len(payload) > MAX_PAYLOAD:
        raise ValueError(f"payload too long: {len(payload)} > {MAX_PAYLOAD}")
    return cobs_encode(bytes([frame_type]) + payload) + b"\x00"


def _clamp(value: float, low: float, high: float) -> float:
    if not math.isfinite(value):
        return 0.0
    return max(low, min(high, value))


def encode_drive(steering_v: float, speed_mps: float, brake_fraction: float) -> bytes:
    """DRIVE frame in wire units, as given: steering_v in sensor volts from
    straight ahead (+ = left). The firmware clamps each value and drops the
    frame if any is non-finite. Values beyond f32 range raise OverflowError;
    encode_command() clamps first."""
    return encode_frame(TYPE_DRIVE, struct.pack("<fff", steering_v, speed_mps,
                                                brake_fraction))


def encode_command(steering_v: float, speed_mph: float, brake_percent: float,
                   steer_min: float = -STEER_LIMIT_V,
                   steer_max: float = STEER_LIMIT_V,
                   speed_max: float = SPEED_MAX_MPH,
                   brake_min: float = 0.0) -> bytes:
    """DRIVE frame from operator units: steering in sensor volts from straight
    ahead (+ = left), speed mph, brake percent. Clamped to the firmware's
    limits (non-finite values to 0), then sent as m/s and a 0..1 brake
    fraction. In bench and calibrate modes the steering value sets an
    open-loop motor rate, its share of STEER_LIMIT_V. Bench mode reads the
    brake as a signed motor rate; pass brake_min=-BRAKE_MAX_PERCENT for it."""
    steering = _clamp(steering_v, steer_min, steer_max)
    speed = _clamp(speed_mph, 0.0, speed_max) * MPH_TO_MPS
    brake = _clamp(brake_percent, brake_min, BRAKE_MAX_PERCENT) / 100.0
    return encode_drive(steering, speed, brake)


def encode_failsafe(reason: int) -> bytes:
    """Asks the firmware for failsafe braking (same as a comms timeout) while
    keeping the link alive."""
    return encode_frame(TYPE_FAILSAFE, struct.pack("<B", reason & 0xFF))


def encode_clutch(engaged: bool) -> bytes:
    """Bench and calibrate modes only: engage or release the clutches.
    Doesn't keep the link alive."""
    return encode_frame(TYPE_CLUTCH, struct.pack("<B", 1 if engaged else 0))


def encode_steer_trim(step_v: float) -> bytes:
    """Shifts straight ahead by step_v sensor volts (+ = left) and the limits with it,
    once per message. The firmware caps the total and clears it on reset (bench
    mode also on each clutch engage). Doesn't keep the link alive.
    One step never needs to exceed the full trim range, so it's clamped to
    that (a non-finite step to 0)."""
    span = 2.0 * STEER_TRIM_MAX_V
    return encode_frame(TYPE_STEER_TRIM, struct.pack("<f", _clamp(step_v, -span, span)))


def encode_mode(mode: int) -> bytes:
    """Asks the board to reboot into mode (MODE_*). The firmware ignores it,
    without a reply, if the mode is already running or the vehicle may be
    moving; link.set_mode() sends it and waits for the result. It isn't a
    command: it neither engages the clutches nor keeps the link alive."""
    if mode not in MODE_NAMES:
        raise ValueError(f"unknown mode {mode!r}; expected one of "
                         f"{', '.join(f'{m} ({n})' for m, n in MODE_NAMES.items())}")
    return encode_frame(TYPE_MODE, struct.pack("<B", mode))


_TELEMETRY = struct.Struct("<ffffffffHffiBB")
assert _TELEMETRY.size == TELEMETRY_PAYLOAD


@dataclass(frozen=True)
class Telemetry:
    steering_v: float            # sensor volts from straight ahead, + = left, unclamped
    brake_fraction: float        # measured brake, 0..1 of full (can read slightly below 0)
    wheel_front_left: float      # wheel speeds in rot/s (magnitudes)
    wheel_front_right: float
    wheel_back_right: float
    wheel_back_left: float
    speed_mps: float             # vehicle speed, rear-wheel average
    throttle_fraction: float     # throttle PWM duty, 0..1
    status: int
    steering_volts: float        # raw steering sensor reading (absolute volts)
    brake_volts: float
    # Brake motor steps past where the clutches engaged (+ = applying).
    brake_steps: int = 0
    mode: int = MODE_UNKNOWN     # MODE_*
    protocol_version: int = VERSION

    # Display units.
    @property
    def brake_percent(self) -> float:
        return self.brake_fraction * 100.0

    @property
    def throttle_percent(self) -> float:
        return self.throttle_fraction * 100.0

    @property
    def speed_mph(self) -> float:
        return self.speed_mps / MPH_TO_MPS

    @property
    def rpm_front_left(self) -> float:
        return self.wheel_front_left * 60.0

    @property
    def rpm_front_right(self) -> float:
        return self.wheel_front_right * 60.0

    @property
    def rpm_back_right(self) -> float:
        return self.wheel_back_right * 60.0

    @property
    def rpm_back_left(self) -> float:
        return self.wheel_back_left * 60.0

    @property
    def mode_name(self) -> str:
        return mode_name(self.mode)

    @property
    def vehicle_mode(self) -> bool:
        return self.mode == MODE_VEHICLE

    @property
    def calibration_mode(self) -> bool:
        return self.mode == MODE_CALIBRATE

    @property
    def command_active(self) -> bool:
        return bool(self.status & STATUS_COMMAND_ACTIVE)

    @property
    def steer_sensor_ok(self) -> bool:
        return bool(self.status & STATUS_STEER_SENSOR_OK)

    @property
    def brake_sensor_ok(self) -> bool:
        return bool(self.status & STATUS_BRAKE_SENSOR_OK)

    @property
    def steer_at_limit(self) -> bool:
        return bool(self.status & STATUS_STEER_AT_LIMIT)

    @property
    def brake_at_limit(self) -> bool:
        return bool(self.status & STATUS_BRAKE_AT_LIMIT)

    @property
    def failsafe_braking(self) -> bool:
        return bool(self.status & STATUS_FAILSAFE_BRAKING)

    @property
    def host_link_active(self) -> bool:
        return bool(self.status & STATUS_HOST_LINK_ACTIVE)

    @property
    def failsafe_requested(self) -> bool:
        return bool(self.status & STATUS_FAILSAFE_REQUESTED)

    @property
    def bench_mode(self) -> bool:
        return self.mode == MODE_BENCH or bool(self.status & STATUS_BENCH_MODE)

    @property
    def clutches_engaged(self) -> bool:
        return bool(self.status & STATUS_CLUTCHES_ENGAGED)

    @property
    def faults(self) -> list[str]:
        return [name for bit, name in AXIS_FAULTS.items() if self.status & bit]

    @property
    def steer_wrap_risk(self) -> bool:
        """Steering isn't zeroed and straight ahead would be taken from a
        reading where the +/-STEER_LIMIT_V window reaches the sensor's
        wrap-around, so the firmware won't zero it (STEER_ZERO_V_MIN/MAX)."""
        return (not self.steer_calibrated and self.steer_sensor_ok
                and not STEER_ZERO_V_MIN <= self.steering_volts <= STEER_ZERO_V_MAX)

    @property
    def steer_calibrated(self) -> bool:
        return not self.status & STATUS_STEER_UNCALIBRATED

    @property
    def brake_calibrated(self) -> bool:
        return not self.status & STATUS_BRAKE_UNCALIBRATED

    @classmethod
    def from_payload(cls, payload: bytes) -> "Telemetry":
        """Parses a TELEMETRY payload (after the type byte). ValueError if it
        isn't TELEMETRY_PAYLOAD bytes or reports another protocol version."""
        if len(payload) != TELEMETRY_PAYLOAD:
            raise ValueError(f"telemetry payload must be {TELEMETRY_PAYLOAD} bytes, "
                             f"got {len(payload)}")
        (steering, brake, fl, fr, br, bl, speed, throttle, status, steer_v, brake_v,
         brake_steps, mode, version) = _TELEMETRY.unpack(payload)
        if version != VERSION:
            raise ValueError(f"telemetry protocol version {version}, expected {VERSION}")
        return cls(steering, brake, fl, fr, br, bl, speed, throttle, status, steer_v,
                   brake_v, brake_steps, mode, version)


@dataclass(frozen=True)
class Frame:
    type: int
    payload: bytes


class FrameParser:
    """Splits a byte stream at 0x00 and COBS-decodes each frame, with the same
    rules as proto_rx_push(): a run longer than MAX_ENCODED bytes or one that
    doesn't decode is dropped (bad_frames), and empty runs are skipped. Type
    and length are the caller's to check.

    Unless synced, everything before the first 0x00 is dropped without
    counting it: a port opened mid-stream starts inside a frame."""

    def __init__(self, synced: bool = False) -> None:
        self._buffer = bytearray()
        self._overflow = False
        self._synced = synced
        self.good_frames = 0
        self.bad_frames = 0

    def feed(self, data: bytes) -> Iterator[Frame]:
        for byte in data:
            if byte:
                if len(self._buffer) < MAX_ENCODED:
                    self._buffer.append(byte)
                else:
                    self._overflow = True
                continue
            encoded, overflow = bytes(self._buffer), self._overflow
            self._buffer.clear()
            self._overflow = False
            if not self._synced:
                self._synced = True
                continue
            if not encoded and not overflow:
                continue
            decoded = None if overflow else cobs_decode(encoded)
            if not decoded:
                self.bad_frames += 1
                continue
            self.good_frames += 1
            yield Frame(decoded[0], decoded[1:])
