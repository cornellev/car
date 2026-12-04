"""python3 -m unittest test_igvc_protocol, from this folder"""

import unittest

from igvc_protocol import STOP_LINE, LineReader, drive_line, parse_telemetry, steer_line


class Lines(unittest.TestCase):
    def test_commands(self) -> None:
        self.assertEqual(drive_line(0.25), b"D 0.2500\n")
        self.assertEqual(drive_line(-3), b"D -1.0000\n")
        self.assertEqual(steer_line(-400), b"S -400\n")
        self.assertEqual(steer_line(12), b"S 12\n")
        self.assertEqual(STOP_LINE, b"X\n")

    def test_telemetry(self) -> None:
        t = parse_telemetry("T -123 45 1")
        assert t is not None
        self.assertEqual((t.position, t.remaining, t.commands_arriving), (-123, 45, True))
        t = parse_telemetry("T 0 0 0")
        assert t is not None
        self.assertFalse(t.commands_arriving)
        for bad in ("", "T 1 2", "T 1 2 x", "E S abc", "T 1 2 3 4"):
            self.assertIsNone(parse_telemetry(bad))

    def test_reader_splits_crlf_and_drops_overlong(self) -> None:
        reader = LineReader()
        stream = b"T 1 2 1\r\n" + b"x" * 500 + b"\nT 3 4 0\r\n"
        lines = reader.feed(stream[:5]) + reader.feed(stream[5:])
        self.assertEqual(lines, ["T 1 2 1", "T 3 4 0"])


if __name__ == "__main__":
    unittest.main()
