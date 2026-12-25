"""Read-only, depth-verified trigger for handing patrol back to pickup."""

from __future__ import annotations

import math
from collections.abc import Mapping, Sequence


MISSION_CLASSES = frozenset({"yellow_cube", "zucchini", "bowl"})


class MissionTargetConfirmation:
    """Confirm the first visible remaining class using distinct camera frames."""

    def __init__(self, remaining_classes: frozenset[str], consecutive: int = 3):
        if not remaining_classes or not remaining_classes <= MISSION_CLASSES or consecutive < 1:
            raise ValueError("invalid remaining classes or confirmation count")
        self.remaining_classes = remaining_classes
        self.consecutive = consecutive
        self.candidate = None
        self.count = 0
        self.last_frame = None

    def observe(self, detections, frame_id):
        if frame_id == self.last_frame:
            return None
        self.last_frame = frame_id
        if self.candidate and has_pickup_target(detections, self.candidate):
            self.count += 1
        else:
            self.candidate = first_verified_mission_class(detections, self.remaining_classes)
            self.count = 1 if self.candidate else 0
        return self.candidate if self.count >= self.consecutive else None


def has_pickup_target(
    detections: Sequence[Mapping[str, object]],
    target_class: str,
    *,
    minimum_confidence: float = 0.70,
    minimum_depth_m: float = 0.25,
    maximum_depth_m: float = 3.0,
) -> bool:
    """Require a real RGB-D candidate; this never authorizes robot motion."""
    for item in detections:
        if item.get("class_name") != target_class or item.get("accepted") is not True:
            continue
        if item.get("status") != "depth_verified":
            continue
        try:
            confidence = float(item["confidence"])
            depth_m = float(item["distance_m"])
        except (KeyError, TypeError, ValueError):
            continue
        if (
            math.isfinite(confidence)
            and confidence >= minimum_confidence
            and math.isfinite(depth_m)
            and minimum_depth_m <= depth_m <= maximum_depth_m
        ):
            return True
    return False


def first_verified_mission_class(
    detections: Sequence[Mapping[str, object]],
    remaining_classes: frozenset[str],
) -> str | None:
    """Choose a verified, still-unprocessed class from one camera frame.

    The caller owns temporal confirmation.  When several classes first appear
    in the same frame, use the nearest valid depth, then confidence, then a
    stable class-name tie break.  This function never authorizes motion.
    """
    if not remaining_classes <= MISSION_CLASSES:
        raise ValueError("unknown mission class")
    candidates: list[tuple[float, float, str]] = []
    for item in detections:
        class_name = item.get("class_name")
        if not isinstance(class_name, str) or class_name not in remaining_classes:
            continue
        if not has_pickup_target([item], class_name):
            continue
        candidates.append((float(item["distance_m"]), -float(item["confidence"]), class_name))
    return min(candidates)[2] if candidates else None
