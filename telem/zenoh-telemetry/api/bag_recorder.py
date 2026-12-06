import json
import logging
import threading
import time
from datetime import datetime
from pathlib import Path
from typing import Any, Optional

from mcap.writer import Writer
from read_shm import SensorShmReader


logger = logging.getLogger(__name__)
RECORDING_PERIOD_S = 0.02


class RecorderError(RuntimeError):
    pass


class SharedMemoryUnavailable(RecorderError):
    pass


class BagRecorder:
    def __init__(self, directory: Path):
        self.directory = directory
        self._lock = threading.RLock()
        self._thread: Optional[threading.Thread] = None
        self._stop_event: Optional[threading.Event] = None
        self._file: Optional[str] = None
        self._error: Optional[str] = None

    def status(self) -> dict[str, Any]:
        with self._lock:
            recording = self._thread is not None and self._thread.is_alive()
            return {
                "recording": recording,
                "status": (
                    "recording"
                    if recording
                    else ("error" if self._error else "idle")
                ),
                "file": self._file,
                "error": self._error,
            }

    def start(self) -> dict[str, Any]:
        with self._lock:
            if self._thread is not None and self._thread.is_alive():
                return {**self.status(), "action": "noop"}

            reader = SensorShmReader()
            if not reader.available:
                reader.close()
                raise SharedMemoryUnavailable(
                    "shared memory is unavailable; start the sensor SHM writer first"
                )

            path = self.directory / (
                f"bag_{datetime.now().strftime('%Y%m%d_%H%M%S_%f')}.mcap"
            )
            try:
                self.directory.mkdir(parents=True, exist_ok=True)
                stream = path.open("xb")
                writer = Writer(stream)
                writer.start(profile="json")
                channel_id = writer.register_channel(
                    topic="/spi_data",
                    message_encoding="json",
                    schema_id=0,
                )
            except Exception as exc:
                reader.close()
                try:
                    stream.close()
                except (UnboundLocalError, OSError):
                    pass
                try:
                    path.unlink()
                except FileNotFoundError:
                    pass
                raise RecorderError(f"unable to create MCAP recording: {exc}") from exc

            self._file = f"bags/{path.name}"
            self._error = None
            self._stop_event = threading.Event()
            self._thread = threading.Thread(
                target=self._record,
                args=(reader, stream, writer, channel_id, self._stop_event),
                name="mcap-recorder",
                daemon=True,
            )
            self._thread.start()
            return {**self.status(), "action": "started"}

    def stop(self) -> dict[str, Any]:
        with self._lock:
            thread = self._thread
            stop_event = self._stop_event
            if thread is None:
                return {**self.status(), "action": "noop"}
            if stop_event is not None:
                stop_event.set()
            thread.join()
            self._thread = None
            self._stop_event = None
            result = self.status()
            result["action"] = "stopped" if not result["error"] else "error"
            return result

    def _record(self, reader, stream, writer, channel_id, stop_event) -> None:
        try:
            while not stop_event.is_set():
                snapshot = reader.read_snapshot_dict()
                if snapshot is not None:
                    timestamp = time.time_ns()
                    snapshot["_t_publish_ns"] = timestamp
                    writer.add_message(
                        channel_id=channel_id,
                        log_time=timestamp,
                        publish_time=timestamp,
                        sequence=snapshot["seq"],
                        data=json.dumps(snapshot).encode("utf-8"),
                    )
                    stream.flush()
                stop_event.wait(RECORDING_PERIOD_S)
        except Exception as exc:
            self._error = f"recording failed: {exc}"
            logger.exception("MCAP recording failed")
        finally:
            try:
                writer.finish()
            except Exception as exc:
                if self._error is None:
                    self._error = f"unable to finalize MCAP recording: {exc}"
                logger.exception("Unable to finalize MCAP recording")
            reader.close()
            stream.close()
