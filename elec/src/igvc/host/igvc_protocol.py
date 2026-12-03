"""Frames for the igvc peripheral controller's usb serial link. Matches main.cpp."""

import math
import struct
from dataclasses import dataclass

MSG_DRIVE = 0x01
MSG_TELEMETRY = 0x02

# SteeringHoming::State, in order
HOMING_STATES = ["idle", "right", "drain_right", "center", "drain_center", "ready", "failed"]

_TELEMETRY = struct.Struct("<BiHHBBBf")
assert _TELEMETRY.size == 16


def cobs_encode(data: bytes) -> bytes:
    out = bytearray([0])
    code_at = 0
    code = 1
    for byte in data:
        if byte != 0:
            out.append(byte)
            code += 1
        if byte == 0 or code == 0xFF:
            out[code_at] = code
            code_at = len(out)
            out.append(0)
            code = 1
    out[code_at] = code
    return bytes(out)


def cobs_decode(data: bytes) -> bytes | None:
    out = bytearray()
    i = 0
    while i < len(data):
        code = data[i]
        i += 1
        if code == 0 or i + code - 1 > len(data):
            return None
        block = data[i : i + code - 1]
        if 0 in block:
            return None
        out += block
        i += code - 1
        if code < 0xFF and i < len(data):
            out.append(0)
    return bytes(out)


def drive_frame(steering: float, speed: float) -> bytes:
    """steering and speed in [-1, 1]. Returns the encoded frame, with its 0x00 delimiter."""
    return cobs_encode(struct.pack("<Bff", MSG_DRIVE, steering, speed)) + b"\x00"


@dataclass
class Telemetry:
    steering_pulses: int
    encoder_adc: int
    encoder_raw: int
    encoder_status: int
    status_ok: bool
    encoder_configured: bool
    commands_arriving: bool
    homing: str
    steering_degrees: float

    @property
    def magnet(self) -> str:
        if not self.status_ok:
            return "no i2c"
        if not self.encoder_status & 0x20:
            return "none"
        if self.encoder_status & 0x10:
            return "weak"
        if self.encoder_status & 0x08:
            return "strong"
        return "ok"

    def __str__(self) -> str:
        degrees = "  --  " if math.isnan(self.steering_degrees) else f"{self.steering_degrees:+6.2f}"
        return (
            f"steer {degrees} deg  pulses {self.steering_pulses:+6d}  homing {self.homing:<12}"
            f"  enc raw {self.encoder_raw:4d} adc {self.encoder_adc:4d}  magnet {self.magnet:<6}"
            f"  range {'set' if self.encoder_configured else 'NOT SET'}"
            f"  link {'active' if self.commands_arriving else 'idle'}"
        )


def parse_telemetry(frame: bytes) -> Telemetry | None:
    """frame is one decoded frame. None if it isn't telemetry."""
    if len(frame) != _TELEMETRY.size or frame[0] != MSG_TELEMETRY:
        return None
    _, pulses, adc, raw, status, flags, homing, degrees = _TELEMETRY.unpack(frame)
    return Telemetry(
        steering_pulses=pulses,
        encoder_adc=adc,
        encoder_raw=raw,
        encoder_status=status,
        status_ok=bool(flags & 1),
        encoder_configured=bool(flags & 2),
        commands_arriving=bool(flags & 4),
        homing=HOMING_STATES[homing] if homing < len(HOMING_STATES) else f"?{homing}",
        steering_degrees=degrees,
    )


class FrameReader:
    """Splits a byte stream on 0x00 and decodes each frame."""

    MAX_ENCODED = 64

    def __init__(self) -> None:
        self._buf = bytearray()

    def feed(self, data: bytes) -> list[bytes]:
        frames = []
        for byte in data:
            if byte == 0:
                if 0 < len(self._buf) <= self.MAX_ENCODED:
                    decoded = cobs_decode(bytes(self._buf))
                    if decoded is not None:
                        frames.append(decoded)
                self._buf.clear()
            else:
                self._buf.append(byte)
        return frames
