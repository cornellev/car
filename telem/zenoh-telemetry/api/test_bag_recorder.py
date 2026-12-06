import json
import threading

import pytest
from fastapi import HTTPException
from mcap.reader import make_reader

import bag_recorder
import server
from bag_recorder import BagRecorder


SNAPSHOT = {
    "seq": 2,
    "global_ts": 1234,
    "errcount": 0,
    "power": {"ts": 12, "current": 3.5, "voltage": 48.0},
    "steering": {"ts": 13, "brake_pressure": 0.1, "turn_angle": 0.2},
    "rpm_front": {"ts": 14, "rpm_left": 10.0, "rpm_right": 11.0},
    "rpm_back": {"ts": 15, "rpm_left": 12.0, "rpm_right": 13.0},
    "gps": {"ts": 16, "lat": 42.0, "long": -76.0, "heading": 1.0, "speed": 2.0},
    "motor": {"ts": 17, "rpm": 100.0, "duty_cycle": 0.5},
    "filtered": {"speed": 2.0},
}


class FakeReader:
    def __init__(self, available=True):
        self.available = available
        self.read = threading.Event()

    def read_snapshot_dict(self):
        self.read.set()
        return dict(SNAPSHOT)

    def close(self):
        self.available = False


def test_records_shared_memory_snapshots_as_mcap(tmp_path, monkeypatch):
    reader = FakeReader()
    monkeypatch.setattr(bag_recorder, "SensorShmReader", lambda: reader)
    recorder = BagRecorder(tmp_path)
    monkeypatch.setattr(server, "recorder", recorder)

    started = server.bag_start()
    assert started.action == "started"
    assert reader.read.wait(timeout=1)
    assert server.bag_status().recording is True
    assert server.bag_start().action == "noop"

    stopped = server.bag_stop()
    assert stopped.status == "idle"
    assert stopped.action == "stopped"
    assert stopped.file.startswith("bags/bag_")

    path = tmp_path / stopped.file.removeprefix("bags/")
    with path.open("rb") as stream:
        messages = list(make_reader(stream).iter_messages())

    assert messages
    _, channel, message = messages[0]
    assert channel.topic == "/spi_data"
    assert channel.message_encoding == "json"
    payload = json.loads(message.data)
    assert {key: value for key, value in payload.items() if key != "_t_publish_ns"} == SNAPSHOT
    assert isinstance(payload["_t_publish_ns"], int)


def test_start_requires_shared_memory(tmp_path, monkeypatch):
    reader = FakeReader(available=False)
    monkeypatch.setattr(bag_recorder, "SensorShmReader", lambda: reader)
    monkeypatch.setattr(server, "recorder", BagRecorder(tmp_path))

    with pytest.raises(HTTPException) as exc_info:
        server.bag_start()

    assert exc_info.value.status_code == 503
    assert server.bag_status().recording is False
    assert list(tmp_path.iterdir()) == []
