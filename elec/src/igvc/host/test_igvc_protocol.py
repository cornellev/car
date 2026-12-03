"""python3 -m unittest test_igvc_protocol, from this folder"""

import math
import struct
import unittest

from igvc_protocol import FrameReader, cobs_decode, cobs_encode, drive_frame, parse_telemetry


class Cobs(unittest.TestCase):
    def test_round_trip(self) -> None:
        cases = [b"", b"\x00", b"\x00\x00", b"\x11\x00\x22", bytes(range(1, 255)), bytes(range(256)) * 2]
        for data in cases:
            encoded = cobs_encode(data)
            self.assertNotIn(0, encoded)
            self.assertEqual(cobs_decode(encoded), data)

    def test_known(self) -> None:
        self.assertEqual(cobs_encode(b"\x11\x22\x00\x33"), b"\x03\x11\x22\x02\x33")
        self.assertIsNone(cobs_decode(b"\x05\x11"))


class Frames(unittest.TestCase):
    def test_drive(self) -> None:
        frame = drive_frame(-0.5, 1.0)
        self.assertEqual(frame[-1], 0)
        self.assertEqual(cobs_decode(frame[:-1]), struct.pack("<Bff", 1, -0.5, 1.0))

    def test_telemetry_offsets(self) -> None:
        # built byte by byte at main.cpp's offsets
        frame = bytearray(16)
        frame[0] = 0x02
        frame[1:5] = (-123).to_bytes(4, "little", signed=True)
        frame[5:7] = (2048).to_bytes(2, "little")
        frame[7:9] = (3220).to_bytes(2, "little")
        frame[9] = 0x20
        frame[10] = 0b111
        frame[11] = 5
        frame[12:16] = struct.pack("<f", 4.5)
        t = parse_telemetry(bytes(frame))
        assert t is not None
        self.assertEqual(
            (t.steering_pulses, t.encoder_adc, t.encoder_raw, t.homing, t.steering_degrees),
            (-123, 2048, 3220, "ready", 4.5),
        )
        self.assertTrue(t.status_ok and t.encoder_configured and t.commands_arriving)
        self.assertEqual(t.magnet, "ok")

        frame[12:16] = struct.pack("<f", math.nan)
        frame[10] = 0
        t = parse_telemetry(bytes(frame))
        assert t is not None
        self.assertTrue(math.isnan(t.steering_degrees))
        self.assertEqual(t.magnet, "no i2c")
        self.assertIsNone(parse_telemetry(bytes(frame[:15])))

    def test_reader_splits_and_skips_garbage(self) -> None:
        good = struct.pack("<BiHHBBBf", 2, 1, 2, 3, 0x20, 1, 0, 0.0)
        stream = b"\x05\x11" + b"\x00" + cobs_encode(good) + b"\x00" + cobs_encode(good)
        reader = FrameReader()
        self.assertEqual(reader.feed(stream[:10]) + reader.feed(stream[10:] + b"\x00"), [good, good])


if __name__ == "__main__":
    unittest.main()
