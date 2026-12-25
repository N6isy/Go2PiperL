"""Thin simulator adapter for the standalone navigation module."""

from __future__ import annotations

from typing import Any, Sequence

from go2_navigation import GarbageNavigationController, NavigationFrame, TargetObservation


class AlgSolution:
    """Preserve the simulator-facing API while delegating all logic."""

    def __init__(self, controller: GarbageNavigationController | None = None) -> None:
        self.controller = controller or GarbageNavigationController()

    def predicts(self, detections: Sequence[Any]) -> dict[str, object]:
        targets = tuple(
            self._to_target_observation(item)
            for item in detections
            if bool(getattr(item, "accepted", False))
            and getattr(item, "bearing_deg", None) is not None
        )
        decision = self.controller.update(NavigationFrame(targets=targets))
        completion = decision.completion.to_dict() if decision.completion else None
        return {
            "giveup": False,
            "command": decision.command.as_tuple(),
            "state": decision.state.value,
            "target": decision.active_target_class
            or (decision.completion.class_name if decision.completion else None),
            "target_id": decision.active_target_id,
            "completion": completion,
            "completed_count": decision.completed_count,
        }

    @staticmethod
    def _to_target_observation(item: Any) -> TargetObservation:
        mask = getattr(item, "mask", None)
        image_size = None
        if mask is not None and getattr(mask, "ndim", 0) >= 2:
            height, width = mask.shape[:2]
            image_size = (int(width), int(height))
        bbox = getattr(item, "bbox_xyxy", None)
        return TargetObservation(
            source_id=str(getattr(item, "instance_id", "unknown")),
            class_name=str(getattr(item, "class_name", "unknown")),
            confidence=float(getattr(item, "confidence", 0.0)),
            bearing_deg=float(item.bearing_deg),
            distance_m=(
                None if getattr(item, "depth_m", None) is None else float(item.depth_m)
            ),
            status=str(getattr(item, "status", "unknown")),
            mask_pixels=int(getattr(item, "mask_pixels", 0)),
            mask_fraction=float(getattr(item, "mask_fraction", 0.0)),
            bbox_xyxy=tuple(int(value) for value in bbox) if bbox is not None else None,
            image_size=image_size,
        )

