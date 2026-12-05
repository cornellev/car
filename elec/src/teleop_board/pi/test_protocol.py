import os
import random
import struct
import threading
import time
import unittest

import protocol


def firmware_cobs_encode(data: bytes) -> bytes:
    # Line-for-line port of cobs_encode() in ../src/protocol.c.
    out = bytearray(protocol.cobs_max_encoded(len(data)))
    code_at, written, code = 0, 1, 1
    for byte in data:
        if byte != 0:
            out[written] = byte
            written += 1
            code += 1
        if byte == 0 or code == 0xFF:
            out[code_at] = code
            code_at = written
            written += 1
            code = 1
    out[code_at] = code
    return bytes(out[:written])


def telemetry_payload(steering_v=0.0, brake=0.0, wheels=(0.0, 0.0, 0.0, 0.0), speed=0.0,
                      throttle=0.0, status=0, steer_v=0.0, brake_v=0.0, brake_steps=0,
                      mode=protocol.MODE_VEHICLE, version=protocol.VERSION) -> bytes:
    # Built field by field at the offsets in make_telemetry() (../main.c).
    payload = bytearray(48)
    struct.pack_into("<f", payload, 0, steering_v)
    struct.pack_into("<f", payload, 4, brake)
    for i, wheel in enumerate(wheels):  # FL, FR, BR, BL
        struct.pack_into("<f", payload, 8 + 4 * i, wheel)
    struct.pack_into("<f", payload, 24, speed)
    struct.pack_into("<f", payload, 28, throttle)
    struct.pack_into("<H", payload, 32, status)
    struct.pack_into("<f", payload, 34, steer_v)
    struct.pack_into("<f", payload, 38, brake_v)
    struct.pack_into("<i", payload, 42, brake_steps)
    payload[46] = mode
    payload[47] = version
    return bytes(payload)


def telemetry_frame(**fields) -> bytes:
    return protocol.encode_frame(protocol.TYPE_TELEMETRY, telemetry_payload(**fields))


def decode_one(frame: bytes) -> protocol.Frame:
    (parsed,) = protocol.FrameParser(synced=True).feed(frame)
    return parsed


class CobsTest(unittest.TestCase):
    def test_known_bytes(self):
        # Type 0x01 with f32 -0.5, f32 0.25.
        frame = protocol.encode_frame(0x01, struct.pack("<ff", -0.5, 0.25))
        self.assertEqual(frame, bytes.fromhex("02 01 01 01 02 bf 01 03 80 3e 00"))

    def test_matches_firmware_encoder(self):
        rng = random.Random(1)
        cases = [b"", b"\x00", b"\x00\x00", bytes(range(1, 255)), bytes(range(1, 256)),
                 bytes(range(256)), bytes(600)]
        cases += [bytes(rng.choice((0, 0, rng.randrange(256))) for _ in range(rng.randrange(300)))
                  for _ in range(200)]
        for data in cases:
            encoded = protocol.cobs_encode(data)
            self.assertEqual(encoded, firmware_cobs_encode(data))
            self.assertNotIn(0, encoded)
            self.assertLessEqual(len(encoded), protocol.cobs_max_encoded(len(data)))
            self.assertEqual(protocol.cobs_decode(encoded, max_length=len(data)), data)

    def test_decode_rejects_malformed(self):
        self.assertIsNone(protocol.cobs_decode(b"\x05\x01\x02"))      # code runs past the end
        self.assertIsNone(protocol.cobs_decode(b"\x03\x01\x00"))      # zero inside a block
        self.assertIsNone(protocol.cobs_decode(b"\x01\x00"))          # zero code byte
        self.assertIsNone(protocol.cobs_decode(protocol.cobs_encode(bytes(10)), max_length=9))

    def test_max_encoded_matches_firmware(self):
        # PROTO_MAX_ENCODED: COBS of type + 48-byte telemetry, plus the 0x00.
        self.assertEqual(protocol.MAX_ENCODED, 51)
        worst = protocol.encode_frame(protocol.TYPE_TELEMETRY, bytes(range(1, 49)))
        self.assertLessEqual(len(worst), protocol.MAX_ENCODED)


class EncodeTest(unittest.TestCase):
    def drive(self, frame):
        parsed = decode_one(frame)
        self.assertEqual(parsed.type, protocol.TYPE_DRIVE)
        self.assertEqual(len(parsed.payload), protocol.DRIVE_PAYLOAD)
        return struct.unpack("<fff", parsed.payload)

    def test_drive_is_si_floats(self):
        frame = protocol.encode_drive(-12.5, 2.25, 0.5)
        self.assertEqual(frame, protocol.cobs_encode(b"\x01" + struct.pack("<fff", -12.5, 2.25, 0.5))
                         + b"\x00")
        self.assertEqual(self.drive(frame), (-12.5, 2.25, 0.5))

    def test_command_converts_operator_units(self):
        # Steering goes out as given: sensor volts from straight ahead.
        steering, speed, brake = self.drive(protocol.encode_command(-0.1234, 5.0, 42.5))
        self.assertAlmostEqual(steering, -0.1234, places=6)
        self.assertAlmostEqual(speed, 5.0 * 0.44704, places=6)  # mph -> m/s
        self.assertAlmostEqual(brake, 0.425, places=6)          # percent -> fraction

    def test_command_clamps_to_firmware_limits(self):
        limit = protocol.STEER_LIMIT_V  # 0.7 V either side of straight ahead
        steering, speed, brake = self.drive(protocol.encode_command(1.5, 99.0, 150.0))
        self.assertAlmostEqual(steering, limit, places=4)
        self.assertAlmostEqual(speed, protocol.SPEED_MAX_MPH * protocol.MPH_TO_MPS, places=5)
        self.assertEqual(brake, 1.0)
        self.assertEqual(self.drive(protocol.encode_command(-1.5, -5.0, -1.0))[1:], (0.0, 0.0))
        self.assertAlmostEqual(self.drive(protocol.encode_command(-1.5, 0, 0))[0], -limit,
                               places=4)
        # Old "degree" values can't slip through as huge targets.
        self.assertAlmostEqual(self.drive(protocol.encode_command(104.0, 0, 0))[0], limit,
                               places=4)

    def test_non_finite_values_send_zero(self):
        # The firmware would drop the whole frame; the client never sends one.
        self.assertEqual(self.drive(protocol.encode_command(float("nan"), float("inf"),
                                                            float("nan"))), (0.0, 0.0, 0.0))

    def test_steering_window_is_in_volts(self):
        self.assertAlmostEqual(protocol.STEER_LIMIT_V, 0.7)
        # The trim cap was 10 of the firmware's old "degrees".
        self.assertAlmostEqual(protocol.STEER_TRIM_MAX_V,
                               10 * abs(protocol.STEER_SENSOR_V_PER_DEG), places=3)
        self.assertAlmostEqual(protocol.STEER_ZERO_V_MIN, 0.8)
        self.assertAlmostEqual(protocol.STEER_ZERO_V_MAX, 2.5)

    def test_bench_brake_is_signed(self):
        frame = protocol.encode_command(0.0, 0.0, -42.5, brake_min=-100.0)
        self.assertAlmostEqual(self.drive(frame)[2], -0.425, places=6)
        frame = protocol.encode_command(0.0, 0.0, -150.0, brake_min=-100.0)
        self.assertEqual(self.drive(frame)[2], -1.0)

    def test_failsafe_layout(self):
        frame = protocol.encode_failsafe(protocol.FAILSAFE_REASON_CONTROLLER_LOST)
        self.assertEqual(frame, bytes([0x03, 0x03, 0x01, 0x00]))

    def test_clutch_layout(self):
        self.assertEqual(protocol.encode_clutch(True), bytes([0x03, 0x04, 0x01, 0x00]))
        self.assertEqual(protocol.encode_clutch(False), bytes([0x02, 0x04, 0x01, 0x00]))
        self.assertEqual(decode_one(protocol.encode_clutch(False)),
                         protocol.Frame(protocol.TYPE_CLUTCH, b"\x00"))

    def test_mode_layout(self):
        self.assertEqual(protocol.TYPE_MODE, 0x06)
        self.assertEqual(protocol.encode_mode(protocol.MODE_BENCH),
                         bytes([0x03, 0x06, 0x01, 0x00]))
        # MODE_VEHICLE is 0: the payload byte is a COBS zero.
        self.assertEqual(protocol.encode_mode(protocol.MODE_VEHICLE),
                         bytes([0x02, 0x06, 0x01, 0x00]))
        for mode in protocol.MODE_NAMES:
            parsed = decode_one(protocol.encode_mode(mode))
            self.assertEqual(parsed, protocol.Frame(protocol.TYPE_MODE, bytes([mode])))
            self.assertEqual(len(parsed.payload), protocol.MODE_PAYLOAD)

    def test_mode_rejects_unknown_modes(self):
        for mode in (-1, 3, 255, 256):
            with self.assertRaises(ValueError):
                protocol.encode_mode(mode)

    def test_steer_trim_layout(self):
        parsed = decode_one(protocol.encode_steer_trim(-0.0035))
        self.assertEqual(parsed.type, protocol.TYPE_STEER_TRIM)
        self.assertEqual(parsed.payload, struct.pack("<f", -0.0035))  # volts, + = left
        span = 2 * protocol.STEER_TRIM_MAX_V
        self.assertEqual(decode_one(protocol.encode_steer_trim(0.5)).payload,
                         struct.pack("<f", span))  # an old 0.5 "degree" step is clamped
        self.assertEqual(decode_one(protocol.encode_steer_trim(1e40)).payload,
                         struct.pack("<f", span))
        self.assertEqual(decode_one(protocol.encode_steer_trim(float("nan"))).payload,
                         struct.pack("<f", 0.0))

    def test_rejects_oversize_payload(self):
        with self.assertRaises(ValueError):
            protocol.encode_frame(2, bytes(protocol.MAX_PAYLOAD + 1))


class TelemetryTest(unittest.TestCase):
    def test_fields_follow_main_c_layout(self):
        status = 0b1001_1011_1101 | protocol.STATUS_CLUTCHES_ENGAGED
        frame = telemetry_frame(steering_v=-0.155, brake=0.425, wheels=(1.0, 2.0, 3.0, 4.0),
                                speed=2.5, throttle=0.1234, status=status, steer_v=1.65,
                                brake_v=0.512, brake_steps=-35, mode=protocol.MODE_BENCH)
        parsed = decode_one(frame)
        self.assertEqual(parsed.type, protocol.TYPE_TELEMETRY)
        t = protocol.Telemetry.from_payload(parsed.payload)
        self.assertAlmostEqual(t.steering_v, -0.155, places=6)  # volts from straight ahead
        self.assertAlmostEqual(t.brake_fraction, 0.425, places=6)
        self.assertAlmostEqual(t.brake_percent, 42.5, places=4)
        self.assertEqual((t.wheel_front_left, t.wheel_front_right,
                          t.wheel_back_right, t.wheel_back_left), (1.0, 2.0, 3.0, 4.0))
        self.assertEqual((t.rpm_front_left, t.rpm_back_left), (60.0, 240.0))
        self.assertAlmostEqual(t.speed_mps, 2.5)
        self.assertAlmostEqual(t.speed_mph, 2.5 / 0.44704, places=5)
        self.assertAlmostEqual(t.throttle_fraction, 0.1234, places=6)
        self.assertAlmostEqual(t.throttle_percent, 12.34, places=4)
        self.assertEqual(t.status, status)
        self.assertTrue(t.command_active)
        self.assertFalse(t.steer_sensor_ok)
        self.assertTrue(t.brake_sensor_ok)
        self.assertTrue(t.steer_at_limit)
        self.assertTrue(t.brake_at_limit)
        self.assertTrue(t.failsafe_braking)
        self.assertEqual(t.faults, ["steering no progress", "brake overtravel"])
        self.assertTrue(t.steer_calibrated)
        self.assertFalse(t.brake_calibrated)
        self.assertTrue(t.clutches_engaged)
        self.assertAlmostEqual(t.steering_volts, 1.65, places=6)
        self.assertAlmostEqual(t.brake_volts, 0.512, places=6)
        self.assertEqual(t.brake_steps, -35)
        self.assertEqual(t.mode, protocol.MODE_BENCH)
        self.assertEqual(t.protocol_version, 6)

    def test_brake_can_read_below_zero(self):
        t = protocol.Telemetry.from_payload(telemetry_payload(brake=-0.02))
        self.assertAlmostEqual(t.brake_percent, -2.0, places=4)

    def test_mode_field(self):
        for mode, name in ((protocol.MODE_VEHICLE, "vehicle"), (protocol.MODE_BENCH, "bench"),
                           (protocol.MODE_CALIBRATE, "calibrate")):
            t = protocol.Telemetry.from_payload(telemetry_payload(mode=mode))
            self.assertEqual(t.mode, mode)
            self.assertEqual(t.mode_name, name)
            self.assertEqual(t.vehicle_mode, mode == protocol.MODE_VEHICLE)
            self.assertEqual(t.bench_mode, mode == protocol.MODE_BENCH)
            self.assertEqual(t.calibration_mode, mode == protocol.MODE_CALIBRATE)

    def test_unknown_mode_is_kept_and_named(self):
        # e.g. 3, the old gamepad build's byte 46.
        t = protocol.Telemetry.from_payload(telemetry_payload(mode=3))
        self.assertEqual(t.mode, 3)
        self.assertEqual(t.mode_name, "unknown (3)")
        self.assertFalse(t.vehicle_mode or t.bench_mode or t.calibration_mode)

    def test_bench_status_bit_alone_means_bench(self):
        t = protocol.Telemetry.from_payload(telemetry_payload(status=protocol.STATUS_BENCH_MODE))
        self.assertTrue(t.bench_mode)

    def test_wrong_length_or_version_rejected(self):
        for length in (20, 22, 26, 47, 49):  # including every v3 telemetry length
            with self.assertRaises(ValueError):
                protocol.Telemetry.from_payload(bytes(length))
        with self.assertRaises(ValueError):
            protocol.Telemetry.from_payload(telemetry_payload(version=5))


class ParserTest(unittest.TestCase):
    def test_split_reads_and_back_to_back_delimiters(self):
        stream = (b"\x00" + telemetry_frame(steering_v=1.0) + b"\x00\x00"
                  + telemetry_frame(steering_v=2.0))
        parser = protocol.FrameParser()
        frames = [f for byte in stream for f in parser.feed(bytes([byte]))]
        self.assertEqual([protocol.Telemetry.from_payload(f.payload).steering_v
                          for f in frames], [1.0, 2.0])
        self.assertEqual(parser.bad_frames, 0)

    def test_drops_the_partial_frame_before_the_first_delimiter(self):
        frame = telemetry_frame(steering_v=3.0)
        parser = protocol.FrameParser()
        frames = list(parser.feed(frame[5:] + frame))
        self.assertEqual(len(frames), 1)
        self.assertEqual((parser.good_frames, parser.bad_frames), (1, 0))

    def test_corrupt_frame_is_dropped_and_next_recovered(self):
        corrupt = bytearray(telemetry_frame(steering_v=1.0))
        corrupt[0] = 0x7F  # first code byte now runs past the end
        parser = protocol.FrameParser(synced=True)
        frames = list(parser.feed(bytes(corrupt) + telemetry_frame(steering_v=2.0)))
        self.assertEqual([protocol.Telemetry.from_payload(f.payload).steering_v
                          for f in frames], [2.0])
        self.assertEqual(parser.bad_frames, 1)

    def test_overlong_run_is_dropped(self):
        parser = protocol.FrameParser(synced=True)
        frames = list(parser.feed(b"\x01" * (protocol.MAX_ENCODED + 5) + b"\x00"
                                  + telemetry_frame(steering_v=4.0)))
        self.assertEqual(len(frames), 1)
        self.assertEqual(parser.bad_frames, 1)

    def test_v3_frames_are_not_telemetry(self):
        # A v3 telemetry frame (A5 5A, version 3, 26-byte payload, CRC) never
        # comes out as v4 telemetry.
        v3 = b"\xA5\x5A\x03\x02\x1A\x07\x00" + bytes(26) + b"\x12\x34\x56\x78"
        parser = protocol.FrameParser(synced=True)
        for frame in parser.feed(v3 * 3):
            self.assertFalse(frame.type == protocol.TYPE_TELEMETRY
                             and len(frame.payload) == protocol.TELEMETRY_PAYLOAD)


class FakeFirmware:
    """Serial stand-in that follows vehicle_accept_packet() and sends v4 telemetry."""

    def __init__(self):
        self.last_accept = None
        self.failsafe_requested = False
        self.accepted = []
        self.clutch_requests = []
        self.trim_steps = []
        self.failsafe_count = 0
        self.parser = protocol.FrameParser(synced=True)
        self.is_open = False
        self.next_telemetry = 0.0
        self.lock = threading.Lock()
        self.port = self.baudrate = self.timeout = self.write_timeout = self.dtr = None

    def open(self):
        self.is_open = True

    def close(self):
        self.is_open = False

    def reset_input_buffer(self):
        pass

    @property
    def in_waiting(self):
        return 0

    def write(self, data):
        with self.lock:
            for frame in self.parser.feed(data):
                length = len(frame.payload)
                if frame.type == protocol.TYPE_CLUTCH and length == protocol.CLUTCH_PAYLOAD:
                    self.clutch_requests.append(frame.payload[0])  # bench rule
                    continue
                if (frame.type == protocol.TYPE_STEER_TRIM
                        and length == protocol.STEER_TRIM_PAYLOAD):
                    self.trim_steps.append(struct.unpack("<f", frame.payload)[0])
                    continue  # doesn't keep the link alive
                is_drive = frame.type == protocol.TYPE_DRIVE and length == protocol.DRIVE_PAYLOAD
                is_failsafe = (frame.type == protocol.TYPE_FAILSAFE
                               and length == protocol.FAILSAFE_PAYLOAD)
                if not is_drive and not is_failsafe:
                    continue
                self.last_accept = time.monotonic()
                self.failsafe_requested = is_failsafe
                if is_failsafe:
                    self.failsafe_count += 1
                else:
                    self.accepted.append(tuple(round(v, 4) for v in
                                               struct.unpack("<fff", frame.payload)))
        return len(data)

    def read(self, size):
        time.sleep(0.01)
        now = time.monotonic()
        with self.lock:
            if now < self.next_telemetry:
                return b""
            self.next_telemetry = now + 0.05  # 20 Hz like the firmware
            link = self.last_accept is not None and now - self.last_accept <= 0.5
            status = 0
            if link:
                status |= protocol.STATUS_HOST_LINK_ACTIVE
                status |= (protocol.STATUS_FAILSAFE_REQUESTED if self.failsafe_requested
                           else protocol.STATUS_COMMAND_ACTIVE)
            return telemetry_frame(status=status)


@unittest.skipIf(os.environ.get("SKIP_LINK_TESTS"), "link tests disabled")
class LinkTest(unittest.TestCase):
    # set_command(0.25 V, 1.5 mph, 20 %) as it arrives at the firmware.
    SENT = (0.25, round(1.5 * protocol.MPH_TO_MPS, 4), 0.2)

    def run_link(self, firmware, seconds, failsafe=False, clutches=None, trims=()):
        try:
            import link
        except ImportError as error:
            self.skipTest(f"pyserial not installed: {error}")
        vehicle = link.VehicleLink("fake", send_hz=20)
        vehicle._serial = firmware
        with vehicle:
            vehicle.set_command(0.25, 1.5, 20.0)
            vehicle.set_clutches(clutches)
            for step in trims:
                vehicle.send_steer_trim(step)
            if failsafe:
                vehicle.request_failsafe(protocol.FAILSAFE_REASON_CONTROLLER_LOST)
            time.sleep(seconds)
            telemetry, _ = vehicle.latest_telemetry()
        return vehicle, telemetry

    def test_commands_accepted(self):
        firmware = FakeFirmware()
        vehicle, telemetry = self.run_link(firmware, 1.0)
        self.assertTrue(telemetry.command_active)
        self.assertIn(self.SENT, firmware.accepted)
        self.assertEqual(firmware.accepted[-1], (0.25, 0.0, 0.2),
                         "close() must send zero speed, keeping steering and brake")
        self.assertEqual((vehicle.stats.bad_frames, vehicle.stats.ignored_frames), (0, 0))

    def test_no_clutch_frames_unless_requested(self):
        firmware = FakeFirmware()
        self.run_link(firmware, 0.5)
        self.assertEqual(firmware.clutch_requests, [])

    def test_clutch_requests_stream_alongside_commands(self):
        firmware = FakeFirmware()
        vehicle, telemetry = self.run_link(firmware, 1.0, clutches=False)
        self.assertTrue(telemetry.command_active)
        self.assertGreater(len(firmware.clutch_requests), 10)
        self.assertEqual(set(firmware.clutch_requests), {0})

    def test_trim_steps_are_sent_once_each(self):
        firmware = FakeFirmware()
        vehicle, telemetry = self.run_link(firmware, 1.0, trims=(0.0625, 0.0625, -0.0625))
        self.assertTrue(telemetry.command_active)
        self.assertEqual(firmware.trim_steps, [0.0625, 0.0625, -0.0625])

    def test_failsafe_request_streams(self):
        firmware = FakeFirmware()
        vehicle, telemetry = self.run_link(firmware, 2.0, failsafe=True)
        self.assertTrue(telemetry.failsafe_requested)
        self.assertFalse(telemetry.command_active)
        self.assertGreater(firmware.failsafe_count, 20)
        self.assertTrue(firmware.failsafe_requested, "close() must stay in failsafe")

    def test_wrong_telemetry_is_ignored(self):
        firmware = FakeFirmware()
        good = firmware.read

        def read(size):
            data = good(size)
            if data:  # a 47-byte and a version-3 payload ahead of each good frame
                data = (protocol.encode_frame(protocol.TYPE_TELEMETRY, bytes(47))
                        + telemetry_frame(version=3, status=0xFFFF) + data)
            return data

        firmware.read = read
        vehicle, telemetry = self.run_link(firmware, 0.5)
        self.assertEqual(telemetry.status & protocol.STATUS_BENCH_MODE, 0)
        self.assertGreater(vehicle.stats.ignored_frames, 0)


if __name__ == "__main__":
    unittest.main()
