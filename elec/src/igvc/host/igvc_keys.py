"""Key press and release events from a terminal, for the CLI's keyboard drive mode.

Most terminals only send a key's character, again and again while it's held (auto-repeat), and
nothing when it's let go. Terminals with the kitty keyboard protocol (kitty, foot, WezTerm,
Ghostty, recent Alacritty) can also report releases. Terminal uses that protocol when the
terminal supports it, and otherwise HeldKeys guesses a release from the repeats stopping.
"""

import os
import re
import select
import sys
import termios
import time
import tty

PRESS, REPEAT, RELEASE = 1, 2, 3
ESC = "\x1b"
CTRL_C = "\x03"

# kitty protocol flags: 1 disambiguate, 2 report press/repeat/release, 8 every key as an escape code
_KITTY_FLAGS = 1 | 2 | 8
_CTRL = 4  # bit in (modifiers - 1)


def _kitty_event(params: str) -> tuple[str, int] | None:
    """params of a CSI ... u sequence: code[:alternates][;modifiers[:event][;text]]"""
    try:
        fields = params.split(";")
        code = int(fields[0].split(":")[0])
        modifiers, event = 1, PRESS
        if len(fields) > 1 and fields[1]:
            parts = fields[1].split(":")
            modifiers = int(parts[0] or 1)
            if len(parts) > 1 and parts[1]:
                event = int(parts[1])
    except ValueError:
        return None  # e.g. the "?flags u" answer to a protocol query
    if (modifiers - 1) & _CTRL:
        return (CTRL_C, event) if code == ord("c") else None
    return chr(code).lower(), event


def parse(buf: bytes) -> tuple[list[tuple[str, int]], bytes]:
    """Splits terminal input into (key, event) pairs. Returns them and any incomplete tail."""
    events = []
    i = 0
    while i < len(buf):
        if buf[i] != 0x1B:
            events.append((chr(buf[i]).lower(), PRESS))
            i += 1
            continue
        if i + 1 == len(buf):
            break  # a lone ESC: wait to see if a sequence follows
        if buf[i + 1] != ord("["):
            events.append((ESC, PRESS))
            i += 1
            continue
        end = i + 2
        while end < len(buf) and not 0x40 <= buf[end] <= 0x7E:
            end += 1
        if end == len(buf):
            break  # sequence not finished yet
        if buf[end] == ord("u"):
            event = _kitty_event(buf[i + 2 : end].decode("ascii", errors="replace"))
            if event is not None:
                events.append(event)
        i = end + 1  # other sequences (arrows, ...) are ignored
    return events, buf[i:]


class HeldKeys:
    """Which keys are held down.

    With release events, a key is held from press to release. As a backstop for a lost release
    (say the window lost focus), a key that has been repeating counts as released once its
    repeats stop for repeat_gap_s. Without release events, every key counts as repeating: a key
    is held until first_repeat_s after its first press (the keyboard's auto-repeat delay, so
    a held key isn't dropped before its repeats start), then until repeat_gap_s after its
    latest repeat.
    """

    def __init__(self, release_events: bool, first_repeat_s: float = 0.6, repeat_gap_s: float = 0.15) -> None:
        self.release_events = release_events
        self.first_repeat_s = first_repeat_s
        self.repeat_gap_s = repeat_gap_s
        self._held: dict[str, tuple[float, bool]] = {}  # key -> (last seen, has repeated)

    def event(self, key: str, kind: int, now: float) -> None:
        if kind == RELEASE:
            self._held.pop(key, None)
            return
        repeated = kind == REPEAT or (not self.release_events and key in self._held)
        self._held[key] = (now, repeated or self._held.get(key, (0.0, False))[1])

    def held(self, now: float) -> set[str]:
        for key, (seen, repeated) in list(self._held.items()):
            if repeated:
                limit = self.repeat_gap_s
            elif self.release_events:
                continue  # trust the release
            else:
                limit = self.first_repeat_s
            if now - seen > limit:
                del self._held[key]
        return set(self._held)


class Terminal:
    """Puts stdin in cbreak mode and, if the terminal supports it, turns on release events."""

    def __enter__(self) -> "Terminal":
        self.fd = sys.stdin.fileno()
        self._saved = termios.tcgetattr(self.fd)
        tty.setcbreak(self.fd)  # one key at a time, unechoed
        self._pending = b""
        self.release_events = self._supports_kitty()
        if self.release_events:
            self._write(f"\x1b[>{_KITTY_FLAGS}u")  # push our flags; __exit__ pops them
        return self

    def __exit__(self, *_: object) -> None:
        if self.release_events:
            self._write("\x1b[<u")
        termios.tcsetattr(self.fd, termios.TCSADRAIN, self._saved)

    def _write(self, text: str) -> None:
        sys.stdout.write(text)
        sys.stdout.flush()

    def _supports_kitty(self) -> bool:
        """Asks for the protocol's flags, then for the device attributes, which every terminal
        answers. A flags answer arriving first means the protocol is supported."""
        self._write("\x1b[?u\x1b[c")
        reply = b""
        deadline = time.monotonic() + 0.5
        while time.monotonic() < deadline and not re.search(rb"\x1b\[\?[\d;]*c", reply):
            if select.select([self.fd], [], [], 0.05)[0]:
                reply += os.read(self.fd, 256)
        return re.search(rb"\x1b\[\?\d*u", reply) is not None

    def read(self, timeout: float) -> list[tuple[str, int]]:
        """(key, PRESS | REPEAT | RELEASE) pairs that arrive within timeout seconds."""
        if not select.select([self.fd], [], [], timeout)[0]:
            if self._pending == b"\x1b":  # nothing followed it: the Esc key on its own
                self._pending = b""
                return [(ESC, PRESS)]
            return []
        events, self._pending = parse(self._pending + os.read(self.fd, 1024))
        return events
