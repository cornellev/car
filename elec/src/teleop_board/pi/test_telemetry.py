import json
import unittest

import protocol

try:
    import telemetry
except ImportError:  # pyserial missing; link.py imports it
    telemetry = None


@unittest.skipIf(telemetry is None, "pyserial not installed")
class TelemetryOutputTest(unittest.TestCase):
    def sample(self, status: int) -> protocol.Telemetry:
        return protocol.Telemetry(steering_v=-0.0302, brake_fraction=0.25,
                                  wheel_front_left=0.0, wheel_front_right=0.0,
                                  wheel_back_right=0.5, wheel_back_left=0.25,
                                  speed_mps=0.4, throttle_fraction=0.0, status=status,
                                  steering_volts=1.183, brake_volts=0.832, brake_steps=1200)

    def test_json_has_every_field(self):
        status = (protocol.STATUS_COMMAND_ACTIVE | protocol.STATUS_STEER_SENSOR_OK
                  | protocol.STATUS_BRAKE_SENSOR_OK | protocol.STATUS_BRAKE_UNCALIBRATED)
        data = json.loads(json.dumps(telemetry.telemetry_dict(self.sample(status))))
        self.assertEqual(data["steering_v"], -0.0302)
        self.assertEqual(data["steering_volts"], 1.183)
        self.assertNotIn("steering_deg", data)
        self.assertEqual(data["wheel_rot_per_s"], {"front_left": 0.0, "front_right": 0.0,
                                                   "back_left": 0.25, "back_right": 0.5})
        self.assertEqual(data["brake_fraction"], 0.25)
        self.assertEqual(data["speed_mps"], 0.4)
        self.assertEqual(data["brake_steps"], 1200)
        self.assertNotIn("sequence", data)
        self.assertTrue(data["command_active"])
        self.assertTrue(data["steer_calibrated"])
        self.assertFalse(data["brake_calibrated"])
        self.assertEqual(data["faults"], [])

    def test_line_shows_values_and_flags(self):
        line = telemetry.format_line(self.sample(protocol.STATUS_BRAKE_SENSOR_OK))
        self.assertIn("steer -0.030 V (sensor 1.183 V)", line)
        self.assertIn("brake  25.0% (0.832 V, +1200 steps)", line)
        self.assertIn("speed  0.9 mph", line)
        self.assertIn("BL   15 BR   30", line)  # rpm from rot/s
        self.assertIn("STEER-SENSOR-FAULT", line)
        self.assertNotIn("BENCH-MODE", line)

    def test_bench_mode_is_flagged(self):
        t = self.sample(protocol.STATUS_BENCH_MODE)
        self.assertTrue(t.bench_mode)
        self.assertIn("BENCH-MODE", telemetry.format_line(t))
        self.assertTrue(telemetry.telemetry_dict(t)["bench_mode"])

    def test_mode_is_reported(self):
        t = protocol.Telemetry(**{**self.sample(0).__dict__, "mode": protocol.MODE_CALIBRATE})
        data = telemetry.telemetry_dict(t)
        self.assertEqual((data["mode"], data["mode_name"]), (2, "calibrate"))
        self.assertNotIn("firmware", data)
        self.assertIn("CALIBRATE-MODE", telemetry.format_line(t))
        bench = protocol.Telemetry(**{**self.sample(0).__dict__, "mode": protocol.MODE_BENCH})
        self.assertIn("BENCH-MODE", telemetry.format_line(bench))

    def test_clutch_state_is_shown(self):
        engaged = self.sample(protocol.STATUS_CLUTCHES_ENGAGED)
        self.assertIn("CLUTCHED", telemetry.format_line(engaged))
        self.assertTrue(telemetry.telemetry_dict(engaged)["clutches_engaged"])
        self.assertNotIn("CLUTCHED", telemetry.format_line(self.sample(0)))


if __name__ == "__main__":
    unittest.main()
