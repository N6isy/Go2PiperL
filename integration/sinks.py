"""Non-actuating sinks for dry-run navigation decisions."""

from __future__ import annotations

import csv
import json
import socket
import threading
import time
from datetime import datetime
from pathlib import Path
from typing import Any


class DryRunLogSink:
    """Print and persist decisions without importing a robot control API."""

    CSV_FIELDS = (
        "wall_time",
        "event",
        "frame_index",
        "navigation_state",
        "active_target_id",
        "active_target_class",
        "forward_mps",
        "lateral_mps",
        "yaw_rate_rps",
        "raw_forward_mps",
        "raw_lateral_mps",
        "raw_yaw_rate_rps",
        "stop_requested",
        "stop_reason",
        "accepted_detections",
        "total_detections",
        "inference_s",
    )

    def __init__(
        self,
        output_root: str | Path,
        *,
        console_interval_s: float = 1.0,
        console_prefix: str = "[DRY-RUN]",
    ) -> None:
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.output_dir = Path(output_root).expanduser().resolve() / stamp
        self.output_dir.mkdir(parents=True, exist_ok=False)
        self.jsonl_path = self.output_dir / "decisions.jsonl"
        self.csv_path = self.output_dir / "decisions.csv"
        self.manifest_path = self.output_dir / "manifest.json"
        self._lock = threading.Lock()
        self._console_lock = threading.Lock()
        self._csv_initialized = False
        self._console_interval_s = max(0.0, float(console_interval_s))
        self._last_console_time = float("-inf")
        self._last_console_stop = False
        self._console_prefix = str(console_prefix)

    def write_manifest(self, manifest: dict[str, Any]) -> None:
        with self.manifest_path.open("w", encoding="utf-8") as handle:
            json.dump(manifest, handle, ensure_ascii=False, indent=2)

    def send(self, record: dict[str, Any]) -> None:
        """Record a supervised command.  This method cannot actuate a robot."""

        payload = dict(record)
        payload.setdefault("wall_time", datetime.now().isoformat(timespec="milliseconds"))
        with self._lock:
            with self.jsonl_path.open("a", encoding="utf-8") as handle:
                handle.write(json.dumps(payload, ensure_ascii=False) + "\n")
            self._append_csv(payload)
        self._print(payload)

    def stop(self, reason: str, *, frame_index: int | None = None) -> None:
        self.send(
            {
                "event": "stop",
                "frame_index": frame_index,
                "navigation_state": "stopped",
                "active_target_id": None,
                "active_target_class": None,
                "command": {
                    "forward_mps": 0.0,
                    "lateral_mps": 0.0,
                    "yaw_rate_rps": 0.0,
                },
                "stop_requested": True,
                "stop_reason": reason,
                "detections": [],
            }
        )

    def _append_csv(self, payload: dict[str, Any]) -> None:
        command = payload.get("command", {})
        raw_command = payload.get("raw_command", command)
        detections = payload.get("detections", [])
        row = {
            "wall_time": payload.get("wall_time"),
            "event": payload.get("event", "decision"),
            "frame_index": payload.get("frame_index"),
            "navigation_state": payload.get("navigation_state"),
            "active_target_id": payload.get("active_target_id"),
            "active_target_class": payload.get("active_target_class"),
            "forward_mps": command.get("forward_mps", 0.0),
            "lateral_mps": command.get("lateral_mps", 0.0),
            "yaw_rate_rps": command.get("yaw_rate_rps", 0.0),
            "raw_forward_mps": raw_command.get("forward_mps", 0.0),
            "raw_lateral_mps": raw_command.get("lateral_mps", 0.0),
            "raw_yaw_rate_rps": raw_command.get("yaw_rate_rps", 0.0),
            "stop_requested": payload.get("stop_requested", False),
            "stop_reason": payload.get("stop_reason"),
            "accepted_detections": sum(
                bool(item.get("accepted", False)) for item in detections
            ),
            "total_detections": len(detections),
            "inference_s": payload.get("inference_s"),
        }
        mode = "a" if self._csv_initialized else "w"
        with self.csv_path.open(mode, newline="", encoding="utf-8") as handle:
            writer = csv.DictWriter(handle, fieldnames=self.CSV_FIELDS)
            if not self._csv_initialized:
                writer.writeheader()
                self._csv_initialized = True
            writer.writerow(row)

    def _print(self, payload: dict[str, Any]) -> None:
        now = time.monotonic()
        stop_requested = bool(payload.get("stop_requested", False))
        urgent = (
            payload.get("event") == "stop"
            or (stop_requested and not self._last_console_stop)
        )
        with self._console_lock:
            if (
                not urgent
                and self._console_interval_s > 0.0
                and now - self._last_console_time < self._console_interval_s
            ):
                self._last_console_stop = stop_requested
                return
            self._last_console_time = now
            self._last_console_stop = stop_requested
        command = payload.get("command", {})
        print(
            "%s frame=%s state=%s target=%s "
            "forward=%+.3f m/s lateral=%+.3f m/s yaw_rate=%+.3f rad/s "
            "stop=%s%s"
            % (
                self._console_prefix,
                payload.get("frame_index", "-"),
                payload.get("navigation_state", "unknown"),
                payload.get("active_target_class", "-"),
                float(command.get("forward_mps", 0.0)),
                float(command.get("lateral_mps", 0.0)),
                float(command.get("yaw_rate_rps", 0.0)),
                stop_requested,
                (
                    f" reason={payload.get('stop_reason')}"
                    if payload.get("stop_reason")
                    else ""
                ),
            ),
            flush=True,
        )


class UdpCommandSink:
    """Send supervised commands to a watchdog-protected ROS gateway."""

    def __init__(self, host: str, port: int) -> None:
        self._target = (str(host), int(port))
        self._socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._socket.setblocking(False)
        self._sequence = 0
        self._lock = threading.Lock()
        self._first_send_time: float | None = None
        self._last_ack_time: float | None = None
        self._ack_timeout_s = 1.0
        self._last_reset_epoch = 0
        self._reset_requested = False

    def send(self, record: dict[str, Any]) -> None:
        with self._lock:
            now = time.monotonic()
            self._drain_ack(now)
            if self._first_send_time is None:
                self._first_send_time = now
            elif (
                self._last_ack_time is None
                and now - self._first_send_time > self._ack_timeout_s
            ) or (
                self._last_ack_time is not None
                and now - self._last_ack_time > self._ack_timeout_s
            ):
                raise RuntimeError(
                    "ROS motion gateway acknowledgment timed out; robot commands "
                    "are not reaching the gateway"
                )
            self._sequence += 1
            command = record.get("command", {})
            payload = {
                "version": 1,
                "sequence": self._sequence,
                "frame_index": record.get("frame_index"),
                "camera_timestamp_ms": record.get("camera_timestamp_ms"),
                "sent_monotonic_s": now,
                "navigation_state": record.get("navigation_state"),
                "active_target_id": record.get("active_target_id"),
                "active_target_class": record.get("active_target_class"),
                "forward_mps": float(command.get("forward_mps", 0.0)),
                "lateral_mps": float(command.get("lateral_mps", 0.0)),
                "yaw_rate_rps": float(command.get("yaw_rate_rps", 0.0)),
                "stop_requested": bool(record.get("stop_requested", False)),
                "stop_reason": record.get("stop_reason"),
                "visible_turn_clearance": record.get("visible_turn_clearance"),
                "active_target_position_body_m": record.get(
                    "active_target_position_body_m"
                ),
            }
            self._socket.sendto(
                json.dumps(payload, separators=(",", ":")).encode("utf-8"),
                self._target,
            )

    def _drain_ack(self, now: float) -> None:
        while True:
            try:
                data, peer = self._socket.recvfrom(8192)
            except BlockingIOError:
                return
            if peer != self._target:
                continue
            try:
                ack = json.loads(data.decode("utf-8"))
            except (UnicodeDecodeError, json.JSONDecodeError):
                continue
            if ack.get("version") != 1 or ack.get("gateway") != "ok":
                continue
            self._last_ack_time = now
            reset_epoch = int(ack.get("reset_epoch", 0))
            if reset_epoch > self._last_reset_epoch:
                self._last_reset_epoch = reset_epoch
                self._reset_requested = True
            if ack.get("latched_reason"):
                raise RuntimeError(
                    f"ROS motion gateway stopped: {ack['latched_reason']}"
                )

    def consume_reset_requested(self) -> bool:
        """Return a one-shot request to release the completed visual target."""
        with self._lock:
            requested = self._reset_requested
            self._reset_requested = False
            return requested

    def stop(self, reason: str, *, frame_index: int | None = None) -> None:
        record = {
            "navigation_state": "stopped",
            "active_target_id": None,
            "active_target_class": None,
            "command": {
                "forward_mps": 0.0,
                "lateral_mps": 0.0,
                "yaw_rate_rps": 0.0,
            },
            "stop_requested": True,
            "stop_reason": reason,
        }
        for _ in range(3):
            try:
                self.send(record)
            except RuntimeError:
                # A missing receiver cannot prevent local shutdown.
                pass

    def close(self) -> None:
        self._socket.close()


class CompositeCommandSink:
    """Fan one supervised record out to logging and optional command sinks."""

    def __init__(self, *sinks: Any) -> None:
        self._sinks = sinks

    def send(self, record: dict[str, Any]) -> None:
        for sink in self._sinks:
            sink.send(record)

    def stop(self, reason: str, *, frame_index: int | None = None) -> None:
        for sink in self._sinks:
            sink.stop(reason, frame_index=frame_index)
