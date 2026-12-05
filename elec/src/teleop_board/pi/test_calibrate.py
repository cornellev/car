import contextlib
import io
import os
import unittest

import protocol

try:
    import calibrate
except ImportError:  # pyserial missing; link.py imports it
    calibrate = None

HERE = os.path.dirname(os.path.abspath(__file__))
CONFIG_H = os.path.join(HERE, "..", "src", "config.h")
SLOPE = 0.006715


@unittest.skipIf(calibrate is None, "pyserial not installed")
class SteeringResultTest(unittest.TestCase):
    def test_asymmetric_limits_from_straight_ahead(self):
        # Zero at 1.2 V, right 0.4 V below it, left 0.47 V above it.
        r = calibrate.steering_result(1.2, 0.8, 1.67, 1.203, SLOPE, left_jog_dv=0.3)
        self.assertAlmostEqual(r.min_v, -0.4)
        self.assertAlmostEqual(r.max_v, 0.47)
        self.assertAlmostEqual(r.v_per_deg, SLOPE)
        self.assertAlmostEqual(r.return_v, 0.003)
        self.assertFalse(r.step_sign_flipped)
        self.assertEqual(calibrate.check_steering(r), [])

    def test_sensor_running_the_other_way_flips_the_scale(self):
        # Volts from straight ahead are + = left whichever way the sensor runs.
        r = calibrate.steering_result(1.2, 1.6, 0.73, 1.19, SLOPE, left_jog_dv=-0.3)
        self.assertAlmostEqual(r.v_per_deg, -SLOPE)
        self.assertAlmostEqual(r.min_v, -0.4)
        self.assertAlmostEqual(r.max_v, 0.47)
        self.assertAlmostEqual(r.return_v, 0.01)
        right, left = calibrate.limit_volts(r)
        self.assertAlmostEqual(right, 0.4)
        self.assertAlmostEqual(left, 0.47)
        self.assertFalse(r.step_sign_flipped)

    def test_left_arrow_turning_right_means_step_sign_flipped(self):
        r = calibrate.steering_result(1.2, 1.2 - 60 * SLOPE, 1.2 + 70 * SLOPE,
                                      None, SLOPE, left_jog_dv=-0.3)
        self.assertTrue(r.step_sign_flipped)

    def test_never_jogged_left_leaves_step_sign_unknown(self):
        r = calibrate.steering_result(1.2, 1.0, 1.6, None, SLOPE, left_jog_dv=0.0)
        self.assertIsNone(r.step_sign_flipped)

    def test_limits_too_close_to_straight_ahead_are_a_problem(self):
        # 0.02 V is about 3 of the firmware's old "degrees": below MIN_STEER_V.
        r = calibrate.steering_result(1.2, 1.18, 1.67, None, SLOPE, left_jog_dv=0.0)
        problems = calibrate.check_steering(r)
        self.assertEqual(len(problems), 1)
        self.assertIn("right limit reads -0.020 V", problems[0])

    def test_both_points_on_one_side_is_a_problem(self):
        # Right and left both above straight ahead.
        r = calibrate.steering_result(1.2, 1.2 + 10 * SLOPE, 1.2 + 70 * SLOPE,
                                      None, SLOPE, left_jog_dv=0.0)
        self.assertTrue(calibrate.check_steering(r))

    def test_values_are_config_literals(self):
        r = calibrate.SteeringResult(1.2168, -0.4032, 0.47, -SLOPE, None, None)
        self.assertEqual(calibrate.steering_values(r),
                         {"STEER_SENSOR_V_CENTER": "1.217f",
                          "STEER_LIMIT_V": "0.403f",  # the nearer side
                          "STEER_SENSOR_V_PER_DEG": "-0.006715f"})


@unittest.skipIf(calibrate is None, "pyserial not installed")
class JogTest(unittest.TestCase):
    def setUp(self):
        self.jog = calibrate.Jog()
        self.slow = calibrate.JOG_SPEEDS[0]

    def test_tap_nudges_slowly_then_stops(self):
        self.jog.press(1, 0.0)
        self.assertEqual(self.jog.fraction(0.1, 0.25), self.slow)
        self.assertEqual(self.jog.fraction(calibrate.JOG_TAP_S - 0.01, 0.25), self.slow)
        self.assertEqual(self.jog.fraction(calibrate.JOG_TAP_S + 0.01, 0.25), 0.0)

    def test_hold_runs_at_selected_speed_and_stops_soon_after_release(self):
        self.jog.press(-1, 0.0)
        now = 0.5  # terminal starts repeating
        while now < 2.0:
            self.jog.press(-1, now)
            self.assertEqual(self.jog.fraction(now, 0.25), -0.25)
            now += 0.033
        last = now - 0.033
        self.assertEqual(self.jog.fraction(last + calibrate.JOG_REPEAT_S - 0.01, 0.25), -0.25)
        self.assertEqual(self.jog.fraction(last + calibrate.JOG_REPEAT_S + 0.01, 0.25), 0.0)

    def test_reversing_starts_as_a_nudge(self):
        self.jog.press(1, 0.0)
        self.jog.press(1, 0.5)
        self.jog.press(-1, 0.53)
        self.assertEqual(self.jog.fraction(0.55, 0.25), -self.slow)

    def test_top_speed_raised(self):
        self.assertGreaterEqual(max(calibrate.JOG_SPEEDS), 0.25)


class FakeLink:
    """Telemetry-only VehicleLink stand-in for the mode checks."""

    def __init__(self, mode, clutches_engaged=False):
        status = protocol.STATUS_CLUTCHES_ENGAGED if clutches_engaged else 0
        self.telemetry = protocol.Telemetry(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, status,
                                            1.2, 0.4, mode=mode)
        self.error = None

    def __call__(self, *args, **kwargs):
        return self

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        pass

    def latest_telemetry(self):
        return self.telemetry, 0.0


@unittest.skipIf(calibrate is None, "pyserial not installed")
class SteeringModeTest(unittest.TestCase):
    def setUp(self):
        self.real_link = calibrate.VehicleLink

    def tearDown(self):
        calibrate.VehicleLink = self.real_link

    def test_refuses_vehicle_and_bench_mode(self):
        for mode in (protocol.MODE_VEHICLE, protocol.MODE_BENCH):
            calibrate.VehicleLink = FakeLink(mode)
            with self.assertRaisesRegex(RuntimeError, "needs calibrate mode"):
                calibrate.run_steering("fake", SLOPE)


@unittest.skipIf(calibrate is None, "pyserial not installed")
class MainSwitchesModeTest(unittest.TestCase):
    """main() runs the calibration in calibrate mode and returns to vehicle
    mode afterwards, also when it's interrupted."""

    def setUp(self):
        self.real = calibrate.temporary_mode, calibrate.run_steering, calibrate.default_port
        self.events = []
        events = self.events

        class Switch:
            port = "/dev/ttyACM1"

        class FakeTemporaryMode:
            def __init__(self, port, mode):
                events.append(("switch", port, mode))

            def __enter__(self):
                return Switch()

            def __exit__(self, *exc):
                events.append(("restore",))
                return False

        calibrate.temporary_mode = FakeTemporaryMode
        calibrate.default_port = lambda port=None: port or "/dev/ttyACM0"

    def tearDown(self):
        calibrate.temporary_mode, calibrate.run_steering, calibrate.default_port = self.real

    def test_cancel_runs_in_calibrate_mode_and_restores(self):
        def run_steering(port, v_per_deg):
            self.events.append(("run", port))
            return None

        calibrate.run_steering = run_steering
        with contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(calibrate.main(["steering"]), 1)
        self.assertEqual(self.events, [("switch", "/dev/ttyACM0", protocol.MODE_CALIBRATE),
                                       ("run", "/dev/ttyACM1"), ("restore",)])

    def test_ctrl_c_restores(self):
        def run_steering(port, v_per_deg):
            raise KeyboardInterrupt

        calibrate.run_steering = run_steering
        with contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(calibrate.main(["steering"]), 1)
        self.assertEqual(self.events[-1], ("restore",))


@unittest.skipIf(calibrate is None, "pyserial not installed")
class UpdateFilesTest(unittest.TestCase):
    def test_sets_value_and_keeps_comment(self):
        text = ("#define STEER_ANGLE_MIN_DEG     (-65.0f) // right limit\n"
                "#define STEER_SENSOR_V_CENTER   1.217f   // straight\n")
        out = calibrate.update_config(text, {"STEER_ANGLE_MIN_DEG": "(-58.2f)",
                                             "STEER_SENSOR_V_CENTER": "1.230f"})
        self.assertEqual(out, "#define STEER_ANGLE_MIN_DEG     (-58.2f) // right limit\n"
                              "#define STEER_SENSOR_V_CENTER   1.230f   // straight\n")

    def test_does_not_match_longer_names(self):
        text = "#define STEER_SENSOR_V_CENTER   1.217f\n#define STEER_SENSOR_V_CENTERX 2.0f\n"
        out = calibrate.update_config(text, {"STEER_SENSOR_V_CENTER": "1.500f"})
        self.assertIn("STEER_SENSOR_V_CENTER   1.500f", out)
        self.assertIn("STEER_SENSOR_V_CENTERX 2.0f", out)

    def test_missing_name_raises(self):
        with self.assertRaises(ValueError):
            calibrate.update_config("#define OTHER 1.0f\n", {"STEER_SENSOR_V_CENTER": "1.5f"})

    def test_protocol_values(self):
        text = "STEER_ANGLE_MIN_DEG = -65.0\nSTEER_ANGLE_MAX_DEG = 65.0\n"
        out = calibrate.update_protocol(text, {"STEER_ANGLE_MIN_DEG": -58.2})
        self.assertEqual(out, "STEER_ANGLE_MIN_DEG = -58.2\nSTEER_ANGLE_MAX_DEG = 65.0\n")

    def test_every_steering_name_is_in_protocol_py(self):
        with open(calibrate.PROTOCOL_PY, encoding="utf-8") as file:
            calibrate.update_protocol(file.read(), {"STEER_LIMIT_V": 1.0,
                                                    "STEER_SENSOR_V_PER_DEG": 1.0})

    @unittest.skipUnless(os.path.exists(CONFIG_H), "firmware source not alongside")
    def test_every_value_is_in_the_firmware_config(self):
        with open(CONFIG_H, encoding="utf-8") as file:
            text = file.read()
        r = calibrate.SteeringResult(1.0, -1.0, 1.0, 1.0, None, None)
        values = calibrate.steering_values(r)
        out = calibrate.update_config(text, values)
        for name, value in values.items():
            self.assertIn(f"{value}", out)
            self.assertRegex(out, rf"#define {name}\s+{value.replace('(', '[(]').replace(')', '[)]')}")


if __name__ == "__main__":
    unittest.main()
