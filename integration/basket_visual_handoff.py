"""Read-only front RGB-D watcher for a map-to-visual return handoff."""

from __future__ import annotations

from dataclasses import dataclass
import math
import os
import threading
import time

from basket_rgbd_detector import YellowBasketDetector
from network_rgbd_source import TcpRgbdSource


@dataclass(frozen=True)
class HandoffConfig:
    map_radius_m: float = 0.85
    max_heading_error_deg: float = 30.0
    # A verified over-close basket must also cancel Nav2, so visual docking
    # can restore stand-off distance instead of navigating still closer.
    min_depth_m: float = 0.20
    # Partial/cropped edge views stay bounded to 0.45 m so they fit safely
    # inside MapStagingEdgeReacquirer's 0.35 m partial-view forward budget.
    max_depth_m: float = 0.45
    # A complete, uncropped yellow basket in front of Go2 near map staging
    # can hand off cleanly up to 0.75 m so Nav2 never needs to grind the
    # final 10-30 cm after turning toward the basket in place.
    full_max_depth_m: float = 0.75
    max_bearing_deg: float = 30.0
    min_confidence: float = 0.70
    required_frames: int = 3
    observation_max_age_s: float = 0.7
    partial_min_width_fraction: float = 0.35
    partial_min_height_fraction: float = 0.40
    partial_max_depth_step_m: float = 0.10
    partial_max_bearing_step_deg: float = 10.0


class HandoffGate:
    """Require a recent, consecutive RGB-D target in a bounded map approach zone."""

    def __init__(self, config: HandoffConfig | None = None) -> None:
        self.config = config or HandoffConfig()
        self.streak = 0
        self.last_frame_id: int | None = None
        self.last_seen_at = 0.0
        self.last_depth_m: float | None = None
        self.last_bearing_deg: float | None = None
        self.last_partial_side: int | None = None

    def observe(self, frame_id: int, observation, now: float) -> None:
        if self.last_frame_id is not None and frame_id <= self.last_frame_id:
            self.streak = 0
            return
        if self.last_seen_at and now - self.last_seen_at > self.config.observation_max_age_s:
            self.streak = 0
            self.last_depth_m = None
            self.last_bearing_deg = None
            self.last_partial_side = None
        self.last_frame_id = frame_id
        config = self.config
        allowed_max_depth = (
            config.max_depth_m
            if (observation is not None and observation.narrow_side_fragment)
            else config.full_max_depth_m
        )
        valid = observation is not None and all(
            math.isfinite(value)
            for value in (
                observation.near_depth_m,
                observation.bearing_deg,
                observation.confidence,
            )
        ) and (
            config.min_depth_m <= observation.near_depth_m <= allowed_max_depth
            and abs(observation.bearing_deg) <= config.max_bearing_deg
            and observation.confidence >= config.min_confidence
        )
        partial_side = None
        if valid and observation.narrow_side_fragment:
            x1, y1, x2, y2 = observation.bbox_xyxy
            height, width = observation.mask.shape
            partial_side = 1 if x2 >= width - 2 else -1
            valid = (
                (x2 - x1) / width >= config.partial_min_width_fraction
                and (y2 - y1) / height >= config.partial_min_height_fraction
                and observation.safety_depth_m > 0.18
                and partial_side * observation.bearing_deg >= 0.0
                and (self.last_partial_side is None or self.last_partial_side == partial_side)
                and (self.last_depth_m is None or
                     abs(observation.near_depth_m - self.last_depth_m)
                     <= config.partial_max_depth_step_m)
                and (self.last_bearing_deg is None or
                     abs(observation.bearing_deg - self.last_bearing_deg)
                     <= config.partial_max_bearing_step_deg)
            )
        self.streak = self.streak + 1 if valid else 0
        if valid:
            self.last_seen_at = now
            self.last_depth_m = observation.near_depth_m
            self.last_bearing_deg = observation.bearing_deg
            self.last_partial_side = partial_side
        else:
            self.last_partial_side = None
            self.last_depth_m = None
            self.last_bearing_deg = None

    def ready(
        self,
        map_distance_m: float,
        heading_error_rad: float,
        now: float,
        *,
        allow_any_approach_heading: bool = False,
        custom_map_radius_m: float | None = None,
    ) -> bool:
        config = self.config
        radius = config.map_radius_m if custom_map_radius_m is None else custom_map_radius_m
        heading_ok = allow_any_approach_heading or (
            math.isfinite(heading_error_rad)
            and heading_error_rad <= math.radians(config.max_heading_error_deg)
        )
        return (
            math.isfinite(map_distance_m)
            and map_distance_m <= radius
            and heading_ok
            and self.streak >= config.required_frames
            and now - self.last_seen_at <= config.observation_max_age_s
        )


class BasketWatcher:
    """Camera-only worker; never publishes a motion command."""

    def __init__(
        self,
        host: str | None = None,
        port: int = 5601,
        config: HandoffConfig | None = None,
    ) -> None:
        resolved_host = host or os.environ.get("GO2_RGBD_HOST", "192.168.123.18")
        self.source = TcpRgbdSource(host=resolved_host, port=port, timeout_s=2.0)
        self.detector = YellowBasketDetector()
        self.gate = HandoffGate(config)
        self.lock = threading.Lock()
        self.stopping = threading.Event()
        self.thread: threading.Thread | None = None
        self.error: str | None = None

    def start(self) -> None:
        # Missing camera is a pre-motion failure, not permission to blindly
        # drive to the basket's nominal map pose.
        self.source.start()
        try:
            first_frame = self.source.read()
        except Exception:
            self.source.stop()
            raise
        first_observation = self.detector.detect(
            first_frame.color_bgr,
            first_frame.aligned_depth_m,
            first_frame.intrinsics,
        )
        with self.lock:
            self.gate.observe(first_frame.frame_id, first_observation, time.monotonic())
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def _run(self) -> None:
        try:
            while not self.stopping.is_set():
                frame = self.source.read()
                observation = self.detector.detect(
                    frame.color_bgr, frame.aligned_depth_m, frame.intrinsics
                )
                with self.lock:
                    self.gate.observe(frame.frame_id, observation, time.monotonic())
        except Exception as error:
            if not self.stopping.is_set():
                self.error = f"{type(error).__name__}: {error}"

    def ready(
        self,
        map_distance_m: float,
        heading_error_rad: float,
        *,
        allow_any_approach_heading: bool = False,
        custom_map_radius_m: float | None = None,
    ) -> bool:
        with self.lock:
            return self.gate.ready(
                map_distance_m,
                heading_error_rad,
                time.monotonic(),
                allow_any_approach_heading=allow_any_approach_heading,
                custom_map_radius_m=custom_map_radius_m,
            )

    def detail(self) -> str:
        with self.lock:
            return (
                f"basket RGB-D streak={self.gate.streak}, "
                f"near={self.gate.last_depth_m}, bearing={self.gate.last_bearing_deg}, "
                f"handoff_max_near=({self.gate.config.max_depth_m:.2f}m partial / "
                f"{self.gate.config.full_max_depth_m:.2f}m full)"
            )

    def stop(self) -> None:
        self.stopping.set()
        self.source.stop()
        if self.thread is not None:
            self.thread.join(timeout=2.5)
