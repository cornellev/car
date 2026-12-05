"""Publish changing, dashboard-shaped telemetry without shared memory."""

import json
import logging
import math
import time

import zenoh

from .transport import SPI_KEY, run_periodic, runtime


class FakePublisher:
    def __init__(self, session):
        self.publisher_ = session.declare_publisher(
            SPI_KEY,
            encoding=zenoh.Encoding.APPLICATION_JSON,
            congestion_control=zenoh.CongestionControl.BLOCK,
        )
        self.logger = logging.getLogger("fake_publisher")
        self.started_at = time.monotonic()
        self.seq = 0

    def timer_callback(self):
        elapsed = time.monotonic() - self.started_at
        now_us = time.monotonic_ns() // 1_000
        phase = 2 * math.pi * elapsed / 20
        front_left = 180 + 35 * math.sin(phase)
        front_right = 180 + 35 * math.sin(phase + 0.15)
        back_left = 175 + 35 * math.sin(phase + 0.3)
        back_right = 175 + 35 * math.sin(phase + 0.45)
        speed = (back_left + back_right) / 2 * math.pi * 0.58166 / 60
        sample_ts = now_us & 0xFFFFFFFF

        snap = {
            "seq": self.seq,
            "global_ts": now_us,
            "errcount": 0,
            "power": {
                "ts": sample_ts,
                "current": 8 + 2 * math.sin(phase),
                "voltage": 48 + 0.5 * math.sin(phase / 2),
            },
            "steering": {
                "ts": sample_ts,
                "brake_pressure": 1 + 0.5 * (1 + math.sin(phase)),
                "turn_angle": 25 * math.sin(phase),
            },
            "rpm_front": {
                "ts": sample_ts,
                "rpm_left": front_left,
                "rpm_right": front_right,
            },
            "rpm_back": {
                "ts": sample_ts,
                "rpm_left": back_left,
                "rpm_right": back_right,
            },
            "gps": {
                "ts": sample_ts,
                "lat": 42.4440 + 0.0001 * math.sin(phase / 3),
                "long": -76.5019 + 0.0001 * math.cos(phase / 3),
                "heading": (90 + 15 * math.sin(phase / 4)) % 360,
                "speed": speed,
            },
            "motor": {
                "ts": sample_ts,
                "rpm": 1200 + 100 * math.sin(phase),
                "duty_cycle": 0.35 + 0.1 * math.sin(phase),
            },
            "filtered": {"speed": speed},
            "_t_publish_ns": time.time_ns(),
        }
        self.publisher_.put(json.dumps(snap))
        self.logger.info("Published fake telemetry: %s", snap)
        self.seq = (self.seq + 1) & 0xFFFFFFFF

    def close(self):
        self.publisher_.undeclare()


def main(args=None):
    with runtime() as (session, stop):
        node = FakePublisher(session)
        try:
            run_periodic(node.timer_callback, 0.02, stop)
        finally:
            node.close()


if __name__ == "__main__":
    main()
