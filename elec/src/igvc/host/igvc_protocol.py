"""Plain text lines for the igvc peripheral controller's usb serial link. Matches main.cpp."""

from dataclasses import dataclass


def drive_line(speed: float) -> bytes:
    """speed in [-1, 1], shared by both drive motors. Resend at least every 200 ms."""
    speed = max(-1.0, min(1.0, speed))
    return f"D {speed:.4f}\n".encode()


def steer_line(steps: int) -> bytes:
    """Turn the steering by steps stepper pulses: positive right, negative left. Never resend."""
    return f"S {int(steps)}\n".encode()


STOP_LINE = b"X\n"


@dataclass
class Telemetry:
    position: int  # steering pulses sent since boot, positive right
    remaining: int  # pulses left in the current move
    commands_arriving: bool

    def __str__(self) -> str:
        return (
            f"steer pulses {self.position:+7d}  remaining {self.remaining:+6d}"
            f"  link {'active' if self.commands_arriving else 'idle'}"
        )


def parse_telemetry(line: str) -> Telemetry | None:
    """line is one line, without its ending. None if it isn't telemetry."""
    words = line.split()
    if len(words) != 4 or words[0] != "T":
        return None
    try:
        position, remaining, link = (int(w) for w in words[1:])
    except ValueError:
        return None
    return Telemetry(position=position, remaining=remaining, commands_arriving=link != 0)


class LineReader:
    """Splits a byte stream into lines. Overlong lines and undecodable bytes are dropped."""

    MAX_LINE = 128

    def __init__(self) -> None:
        self._buf = bytearray()
        self._overflow = False

    def feed(self, data: bytes) -> list[str]:
        lines = []
        for byte in data:
            if byte == ord("\n"):
                if not self._overflow:
                    lines.append(self._buf.decode("ascii", errors="replace").strip())
                self._buf.clear()
                self._overflow = False
            elif len(self._buf) < self.MAX_LINE:
                self._buf.append(byte)
            else:
                self._overflow = True
        return lines
