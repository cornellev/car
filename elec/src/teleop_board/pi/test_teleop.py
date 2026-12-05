import contextlib
import io
import unittest

import protocol
from controls import Command

try:
    from teleop import format_telemetry, parse_args, throttle_hold_reasons
except ImportError:  # pyserial missing; link.py imports it
    format_telemetry = parse_args = throttle_hold_reasons = None

OK_STATUS = (protocol.STATUS_COMMAND_ACTIVE | protocol.STATUS_STEER_SENSOR_OK
             | protocol.STATUS_BRAKE_SENSOR_OK)


def telemetry(status, steering_volts=1.6):
    return protocol.Telemetry(steering_v=0.0, brake_fraction=0.0, wheel_front_left=0.0,
                              wheel_front_right=0.0, wheel_back_right=0.0,
                              wheel_back_left=0.0, speed_mps=0.0, throttle_fraction=0.0,
                              status=status, steering_volts=steering_volts, brake_volts=0.372)


@unittest.skipIf(throttle_hold_reasons is None, "pyserial not installed")
class ThrottleHoldReasonsTest(unittest.TestCase):
    def test_nothing_holding(self):
        self.assertEqual(throttle_hold_reasons(Command(0, 1.0, 0), telemetry(OK_STATUS),
                                               bench=False, link_lost=False), [])

    def test_pi_reason_comes_first(self):
        command = Command(0, 0.0, 0, throttle_hold="DISARMED: press Start/Options to arm")
        reasons = throttle_hold_reasons(command, telemetry(OK_STATUS), False, False)
        self.assertEqual(reasons, ["DISARMED: press Start/Options to arm"])

    def test_vehicle_mode_interlocks(self):
        status = (protocol.STATUS_COMMAND_ACTIVE | protocol.STATUS_BRAKE_UNCALIBRATED
                  | protocol.STATUS_STEER_SENSOR_OK)
        reasons = throttle_hold_reasons(Command(0, 1.0, 0), telemetry(status), False, False)
        self.assertTrue(any("brake sensor fault" in r for r in reasons))
        self.assertTrue(any("brake not calibrated" in r for r in reasons))

    def test_bench_skips_calibration_but_not_brake_stick(self):
        status = (protocol.STATUS_COMMAND_ACTIVE | protocol.STATUS_BENCH_MODE
                  | protocol.STATUS_BRAKE_UNCALIBRATED)
        self.assertEqual(throttle_hold_reasons(Command(0, 1.0, 0), telemetry(status),
                                               bench=True, link_lost=False), [])
        reasons = throttle_hold_reasons(Command(0, 1.0, 0, bench_brake_percent=20.0),
                                        telemetry(status), bench=True, link_lost=False)
        self.assertTrue(any("brake stick" in r for r in reasons))

    def test_link_lost_and_failsafe(self):
        self.assertIn("link lost", throttle_hold_reasons(Command(0, 1.0, 0), None,
                                                         False, True)[0])
        self.assertIn("failsafe", throttle_hold_reasons(Command(0, 0, 0, failsafe=True),
                                                        telemetry(OK_STATUS), False, False)[0])


@unittest.skipIf(format_telemetry is None, "pyserial not installed")
class FormatTelemetryTest(unittest.TestCase):
    def test_mode_banner_follows_telemetry(self):
        def first_line(mode, status=OK_STATUS):
            t = protocol.Telemetry(**{**telemetry(status).__dict__, "mode": mode})
            return format_telemetry(t)[0]

        self.assertTrue(first_line(protocol.MODE_BENCH).startswith("BENCH MODE"))
        self.assertTrue(first_line(protocol.MODE_CALIBRATE).startswith("CALIBRATE MODE"))
        self.assertTrue(first_line(protocol.MODE_VEHICLE).startswith("steering"))

    def test_steering_is_shown_in_volts(self):
        t = protocol.Telemetry(**{**telemetry(OK_STATUS).__dict__, "steering_v": -0.1234})
        self.assertTrue(format_telemetry(t)[0].startswith("steering   -0.123 V     sensor 1.600 V"))


@unittest.skipIf(throttle_hold_reasons is None, "pyserial not installed")
class SteerZeroReasonTest(unittest.TestCase):
    def test_out_of_window_center_is_explained(self):
        status = (protocol.STATUS_COMMAND_ACTIVE | protocol.STATUS_STEER_SENSOR_OK
                  | protocol.STATUS_BRAKE_SENSOR_OK | protocol.STATUS_CLUTCHES_ENGAGED
                  | protocol.STATUS_STEER_UNCALIBRATED)
        t = telemetry(status, steering_volts=0.6)
        reasons = throttle_hold_reasons(Command(0, 1.0, 0), t, False, False)
        self.assertTrue(any("sensor wrap" in r for r in reasons))
        ok = telemetry(status)
        reasons = throttle_hold_reasons(Command(0, 1.0, 0), ok, False, False)
        self.assertIn("steering not zeroed yet", reasons)


@unittest.skipIf(parse_args is None, "pyserial not installed")
class ArgsTest(unittest.TestCase):
    def test_steering_flags_are_volts(self):
        args = parse_args(["--port", "/dev/ttyACM0"])
        self.assertEqual(args.max_steer_v, protocol.STEER_LIMIT_V)  # the whole window
        self.assertAlmostEqual(args.steer_step_v, 0.013)
        self.assertEqual(parse_args(["--max-steer-v", "0.35"]).max_steer_v, 0.35)
        self.assertEqual(parse_args(["--max-steer-v", "5"]).max_steer_v, protocol.STEER_LIMIT_V)

    def test_old_degree_flags_are_rejected(self):
        for argv in (["--max-steer", "30"], ["--steer-step", "2"]):
            with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                parse_args(argv)


if __name__ == "__main__":
    unittest.main()
