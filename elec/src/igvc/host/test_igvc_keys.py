"""python3 -m unittest test_igvc_keys, from this folder"""

import unittest

from igvc_keys import CTRL_C, ESC, PRESS, RELEASE, REPEAT, HeldKeys, parse


class Parse(unittest.TestCase):
    def test_kitty_events(self) -> None:
        # w press, w repeat, w release, shift+e press (code stays lowercase), ctrl+c
        data = b"\x1b[119u\x1b[119;1:2u\x1b[119;1:3u\x1b[101;2u\x1b[99;5u"
        events, rest = parse(data)
        self.assertEqual(events, [("w", PRESS), ("w", REPEAT), ("w", RELEASE), ("e", PRESS), (CTRL_C, PRESS)])
        self.assertEqual(rest, b"")

    def test_plain_keys_and_split_sequences(self) -> None:
        events, rest = parse(b"wD\x1b[11")
        self.assertEqual((events, rest), ([("w", PRESS), ("d", PRESS)], b"\x1b[11"))
        events, rest = parse(rest + b"9;1:3u")
        self.assertEqual((events, rest), ([("w", RELEASE)], b""))

    def test_ignores_other_sequences(self) -> None:
        events, rest = parse(b"\x1b[?11u\x1b[A\x1b[27u\x1bx")
        self.assertEqual(events, [(ESC, PRESS), (ESC, PRESS), ("x", PRESS)])
        self.assertEqual(parse(b"\x1b"), ([], b"\x1b"))


class Held(unittest.TestCase):
    def test_release_events(self) -> None:
        keys = HeldKeys(release_events=True)
        keys.event("w", PRESS, 0.0)
        self.assertEqual(keys.held(5.0), {"w"})  # no repeats (auto-repeat off): wait for the release
        keys.event("w", RELEASE, 5.0)
        self.assertEqual(keys.held(5.0), set())

    def test_lost_release_backstop(self) -> None:
        keys = HeldKeys(release_events=True, repeat_gap_s=0.15)
        keys.event("w", PRESS, 0.0)
        keys.event("w", REPEAT, 0.5)
        self.assertEqual(keys.held(0.6), {"w"})
        self.assertEqual(keys.held(0.7), set())

    def test_guessed_releases(self) -> None:
        keys = HeldKeys(release_events=False, first_repeat_s=0.6, repeat_gap_s=0.15)
        keys.event("w", PRESS, 0.0)
        self.assertEqual(keys.held(0.55), {"w"})  # still before the auto-repeat delay
        keys.event("w", PRESS, 0.5)  # first repeat
        keys.event("w", PRESS, 0.53)
        self.assertEqual(keys.held(0.65), {"w"})
        self.assertEqual(keys.held(0.7), set())  # repeats stopped: let go
        keys.event("s", PRESS, 1.0)  # a tap
        self.assertEqual(keys.held(1.61), set())


if __name__ == "__main__":
    unittest.main()
