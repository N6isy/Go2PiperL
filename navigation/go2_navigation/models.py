"""Dependency-free data contracts at the perception/navigation boundary."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum


class NavigationState(str, Enum):
    SEARCH = "search"
    ALIGN = "align"
    APPROACH = "approach"
    APPROACH_RGB_ONLY = "approach_rgb_only"
    REACQUIRE = "reacquire"
    COMPLETED = "completed"


@dataclass(frozen=True, slots=True)
class VelocityCommand:
    """Robot-body velocity command in SI units."""

    forward_mps: float = 0.0
    lateral_mps: float = 0.0
    yaw_rate_rps: float = 0.0

    def as_tuple(self) -> tuple[float, float, float]:
        return (self.forward_mps, self.lateral_mps, self.yaw_rate_rps)


@dataclass(frozen=True, slots=True)
class TargetObservation:
    """One target observation, independent of a particular vision package.

    ``source_id`` only identifies an instance in the current perception frame.
    The controller owns persistent target IDs and associates observations across
    frames.
    """

    source_id: str
    class_name: str
    confidence: float
    bearing_deg: float
    distance_m: float | None
    status: str
    mask_pixels: int = 0
    mask_fraction: float = 0.0
    bbox_xyxy: tuple[int, int, int, int] | None = None
    image_size: tuple[int, int] | None = None

    @property
    def bottom_margin_px(self) -> int | None:
        if self.bbox_xyxy is None or self.image_size is None:
            return None
        _, height = self.image_size
        return max(0, height - 1 - self.bbox_xyxy[3])


@dataclass(frozen=True, slots=True)
class RobotPose2D:
    """Optional world pose for future map-based navigation and tracking."""

    x_m: float
    y_m: float
    yaw_rad: float


@dataclass(frozen=True, slots=True)
class ObstacleObservation:
    """Optional obstacle disc in the robot body frame."""

    x_m: float
    y_m: float
    radius_m: float = 0.0
    source: str = "unknown"


@dataclass(frozen=True, slots=True)
class NavigationFrame:
    """All navigation inputs belonging to one perception update."""

    targets: tuple[TargetObservation, ...]
    robot_pose: RobotPose2D | None = None
    obstacles: tuple[ObstacleObservation, ...] = ()
    timestamp_s: float | None = None


@dataclass(frozen=True, slots=True)
class CompletionEvent:
    """One-shot event emitted when the active target is considered reached."""

    target_id: int
    class_name: str
    reason: str
    distance_m: float | None

    def to_dict(self) -> dict[str, object]:
        return {
            "target_id": self.target_id,
            "class_name": self.class_name,
            "reason": self.reason,
            "distance_m": self.distance_m,
        }


@dataclass(frozen=True, slots=True)
class NavigationDecision:
    """Command plus observable controller state for one update."""

    command: VelocityCommand
    state: NavigationState
    active_target_id: int | None
    active_target_class: str | None
    completion: CompletionEvent | None
    completed_count: int

