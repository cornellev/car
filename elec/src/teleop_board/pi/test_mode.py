import contextlib
import io
import struct
import time
import unittest

import protocol
from test_protocol import telemetry_frame

try:
    import serial

    import link
    import mode
except ImportError:  # pyserial missing
    link = None


class FakeBoard:
    """The firmware's side of a mode switch: answers MODE the way
    vehicle_accept_packet() does, and reboots by dropping off USB for
    reboot_s, as mode_reboot_into() does. open() stands in for open_serial()."""

    def __init__(self, mode=protocol.MODE_VEHICLE, rpm=0.0, throttle=0.0, reboot_s=0.3,
                 port="/dev/ttyACM0", comes_back_on=None, comes_back_as=None):
        self.mode = mode
        self.rpm = rpm
        self.throttle = throttle
        self.reboot_s = reboot_s
        self.port = port
        self.comes_back_on = comes_back_on
        self.comes_back_as = comes_back_as
        self.gone_until = 0.0
        self.boots = 0
        self.mode_requests = []
        self.opens = []

    def present(self) -> bool:
        return time.monotonic() >= self.gone_until

    def open(self, port):
        self.opens.append(port)
        if port != self.port or not self.present():
            raise serial.SerialException(f"could not open port {port}")
        return FakePort(self)

    def find(self):
        return self.port if self.present() else None

    def receive(self, frame: protocol.Frame) -> None:
        if frame.type != protocol.TYPE_MODE or len(frame.payload) != protocol.MODE_PAYLOAD:
            return
        requested = frame.payload[0]
        self.mode_requests.append(requested)
        moving = self.rpm > protocol.MODE_SWITCH_MAX_RPM or self.throttle > 0.0
        if requested not in protocol.MODE_NAMES or requested == self.mode or moving:
            return  # ignored, no reply
        self.boots += 1
        self.mode = requested if self.comes_back_as is None else self.comes_back_as
        self.gone_until = time.monotonic() + self.reboot_s
        if self.comes_back_on:
            self.port = self.comes_back_on

    def telemetry(self) -> bytes:
        wheels = (self.rpm / 60.0,) * 4
        return telemetry_frame(mode=self.mode, wheels=wheels, throttle=self.throttle)


class FakePort:
    """One open handle; dead once the board reboots, like a vanished CDC device."""

    def __init__(self, board: FakeBoard) -> None:
        self.board = board
        self.boot = board.boots
        self.parser = protocol.FrameParser(synced=True)
        self.next_telemetry = 0.0
        self.is_open = True

    def check(self) -> None:
        if self.board.boots != self.boot or not self.is_open:
            raise serial.SerialException("device reports readiness to read but returned "
                                         "no data (device disconnected?)")

    @property
    def in_waiting(self):
        self.check()
        return 0

    def read(self, size):
        self.check()
        time.sleep(0.01)
        now = time.monotonic()
        if now < self.next_telemetry:
            return b""
        self.next_telemetry = now + 0.05  # 20 Hz like the firmware
        return self.board.telemetry()

    def write(self, data):
        self.check()
        for frame in self.parser.feed(data):
            self.board.receive(frame)
        return len(data)

    def close(self):
        self.is_open = False


@unittest.skipIf(link is None, "pyserial not installed")
class SetModeTest(unittest.TestCase):
    def set_mode(self, board, mode, timeout=3.0, port="/dev/ttyACM0"):
        return link.set_mode(port, mode, timeout=timeout, open_port=board.open,
                             find=board.find)

    def test_switches_across_the_reboot(self):
        board = FakeBoard()
        result = self.set_mode(board, protocol.MODE_BENCH)
        self.assertEqual(board.mode, protocol.MODE_BENCH)
        self.assertEqual(board.boots, 1)
        self.assertEqual(result.telemetry.mode, protocol.MODE_BENCH)
        self.assertEqual(result.previous, protocol.MODE_VEHICLE)
        self.assertTrue(result.changed)
        self.assertEqual(result.port, "/dev/ttyACM0")
        # Reopening was retried while the port was gone.
        self.assertGreater(len(board.opens), 2)

    def test_already_in_mode_returns_at_once(self):
        board = FakeBoard(mode=protocol.MODE_CALIBRATE)
        start = time.monotonic()
        result = self.set_mode(board, protocol.MODE_CALIBRATE)
        self.assertLess(time.monotonic() - start, 0.5)
        self.assertFalse(result.changed)
        self.assertEqual(board.mode_requests, [])
        self.assertEqual(board.boots, 0)

    def test_back_to_vehicle(self):
        board = FakeBoard(mode=protocol.MODE_BENCH)
        result = self.set_mode(board, protocol.MODE_VEHICLE)
        self.assertEqual(result.telemetry.mode, protocol.MODE_VEHICLE)
        self.assertEqual(board.mode_requests, [protocol.MODE_VEHICLE])

    def test_follows_the_port_if_it_moves(self):
        board = FakeBoard(comes_back_on="/dev/ttyACM1")
        result = self.set_mode(board, protocol.MODE_BENCH)
        self.assertEqual(result.port, "/dev/ttyACM1")
        self.assertEqual(result.telemetry.mode, protocol.MODE_BENCH)

    def test_refused_while_a_wheel_turns(self):
        board = FakeBoard(rpm=30.0)
        start = time.monotonic()
        with self.assertRaisesRegex(link.ModeSwitchError, r"refused bench.*wheel is turning"):
            self.set_mode(board, protocol.MODE_BENCH, timeout=1.2)
        self.assertGreaterEqual(time.monotonic() - start, 1.1)
        self.assertEqual(board.mode, protocol.MODE_VEHICLE)
        # Asked again while refused, for the firmware's 3 s throttle hold-off.
        self.assertGreater(len(board.mode_requests), 1)

    def test_refused_with_throttle_on(self):
        board = FakeBoard(mode=protocol.MODE_BENCH, throttle=0.2)
        with self.assertRaisesRegex(link.ModeSwitchError, "throttle is on"):
            self.set_mode(board, protocol.MODE_VEHICLE, timeout=0.8)

    def test_refusal_after_the_hold_off_ends_succeeds(self):
        board = FakeBoard(mode=protocol.MODE_BENCH, throttle=0.2)
        original = board.receive

        def receive(frame):
            if len(board.mode_requests) >= 2:
                board.throttle = 0.0  # the 3 s window ran out
            original(frame)

        board.receive = receive
        result = self.set_mode(board, protocol.MODE_VEHICLE)
        self.assertEqual(result.telemetry.mode, protocol.MODE_VEHICLE)
        self.assertGreaterEqual(len(board.mode_requests), 3)

    def test_silent_refusal_while_stopped_names_the_possible_causes(self):
        board = FakeBoard()
        board.receive = lambda frame: None
        with self.assertRaisesRegex(link.ModeSwitchError, "refused calibrate mode.*may be moving"):
            self.set_mode(board, protocol.MODE_CALIBRATE, timeout=0.8)

    def test_board_that_never_comes_back(self):
        board = FakeBoard(reboot_s=60.0)
        with self.assertRaisesRegex(link.ModeSwitchError, "didn't come back"):
            self.set_mode(board, protocol.MODE_BENCH, timeout=1.0)

    def test_board_that_comes_back_in_another_mode(self):
        board = FakeBoard(comes_back_as=protocol.MODE_VEHICLE)
        with self.assertRaisesRegex(link.ModeSwitchError, "came back in vehicle mode"):
            self.set_mode(board, protocol.MODE_BENCH)

    def test_no_telemetry(self):
        board = FakeBoard()
        board.telemetry = lambda: b""
        with self.assertRaisesRegex(link.ModeSwitchError, "no telemetry"):
            self.set_mode(board, protocol.MODE_BENCH, timeout=0.5)

    def test_port_missing_raises_os_error(self):
        board = FakeBoard()
        with self.assertRaises(OSError):
            self.set_mode(board, protocol.MODE_BENCH, port="/dev/ttyACM9")

    def test_unknown_mode(self):
        with self.assertRaises(ValueError):
            self.set_mode(FakeBoard(), 3)

    def test_mode_frame_starts_with_a_delimiter(self):
        board = FakeBoard()
        written = []
        real_open = board.open

        def open_port(port):
            port_serial = real_open(port)
            real_write = port_serial.write
            port_serial.write = lambda data: (written.append(data), real_write(data))[1]
            return port_serial

        link.set_mode("/dev/ttyACM0", protocol.MODE_BENCH, timeout=3.0, open_port=open_port,
                      find=board.find)
        self.assertEqual(written[0], b"\x00" + protocol.encode_mode(protocol.MODE_BENCH))
        self.assertEqual(struct.unpack("<B", written[0][3:4])[0], protocol.MODE_BENCH)


@unittest.skipIf(link is None, "pyserial not installed")
class TemporaryModeTest(unittest.TestCase):
    def switcher(self, board):
        return lambda port, mode: link.set_mode(port, mode, timeout=3.0, open_port=board.open,
                                                find=board.find)

    def test_switches_back_even_on_ctrl_c(self):
        board = FakeBoard()
        reports = []
        with self.assertRaises(KeyboardInterrupt):
            with link.temporary_mode("/dev/ttyACM0", protocol.MODE_CALIBRATE,
                                     report=reports.append,
                                     switch=self.switcher(board)) as switch:
                self.assertEqual(board.mode, protocol.MODE_CALIBRATE)
                self.assertEqual(switch.telemetry.mode, protocol.MODE_CALIBRATE)
                raise KeyboardInterrupt
        self.assertEqual(board.mode, protocol.MODE_VEHICLE)
        self.assertEqual(board.boots, 2)
        self.assertIn("back to vehicle mode", reports[-1])

    def test_failed_switch_back_is_reported_not_raised(self):
        calls = []

        def switch(port, mode):
            calls.append(mode)
            if mode == protocol.MODE_VEHICLE:
                raise link.ModeSwitchError("refused")
            t = protocol.Telemetry(0, 0, 0, 0, 0, 0, 0, 0, 0, 1.2, 0.4, mode=mode)
            return link.ModeSwitch(port, t, protocol.MODE_VEHICLE)

        reports = []
        with link.temporary_mode("p", protocol.MODE_BENCH, report=reports.append,
                                 switch=switch):
            pass
        self.assertEqual(calls, [protocol.MODE_BENCH, protocol.MODE_VEHICLE])
        self.assertIn("COULDN'T SWITCH BACK TO VEHICLE MODE", reports[-1])
        self.assertIn("power-cycle", reports[-1])


@unittest.skipIf(link is None, "pyserial not installed")
class ModeCliTest(unittest.TestCase):
    def setUp(self):
        self.board = FakeBoard()
        self.real = mode.set_mode, mode.open_serial
        mode.set_mode = lambda port, m, timeout: link.set_mode(
            port, m, timeout=timeout, open_port=self.board.open, find=self.board.find)
        mode.open_serial = self.board.open
        self.output = io.StringIO()
        self.quiet = contextlib.ExitStack()
        self.quiet.enter_context(contextlib.redirect_stdout(self.output))
        self.quiet.enter_context(contextlib.redirect_stderr(self.output))

    def tearDown(self):
        self.quiet.close()
        mode.set_mode, mode.open_serial = self.real

    def test_switch_and_show(self):
        self.assertEqual(mode.main(["bench", "--port", "/dev/ttyACM0"]), 0)
        self.assertEqual(self.board.mode, protocol.MODE_BENCH)
        self.assertEqual(mode.current_mode("/dev/ttyACM0").mode, protocol.MODE_BENCH)
        self.assertEqual(mode.main(["--port", "/dev/ttyACM0"]), 0)
        self.assertIn("bench mode on /dev/ttyACM0 (was vehicle", self.output.getvalue())
        self.assertTrue(self.output.getvalue().endswith("bench mode on /dev/ttyACM0\n"))

    def test_refusal_exits_nonzero(self):
        self.board.rpm = 50.0
        self.assertEqual(mode.main(["calibrate", "--port", "/dev/ttyACM0", "--timeout", "0.5"]),
                         1)
        self.assertEqual(self.board.mode, protocol.MODE_VEHICLE)
        self.assertIn("error: the board refused calibrate mode", self.output.getvalue())


if __name__ == "__main__":
    unittest.main()
