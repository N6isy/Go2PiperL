"""Stateful visual navigation controller with a future obstacle-planner seam."""

from __future__ import annotations

import math
from dataclasses import dataclass

from .models import (
    CompletionEvent,
    NavigationDecision,
    NavigationFrame,
    NavigationState,
    TargetObservation,
    VelocityCommand,
)
from .planner import NavigationPlanner, PassthroughPlanner


@dataclass(frozen=True, slots=True)
class NavigationConfig:
    """Editable controller parameters in SI units and image pixels."""

    # Distances are camera-mount-corrected forward distance (the GUI's Fcam),
    # calibrated from the current Go2/D435i/arm staging geometry.
    desired_distance_m: float = 0.37
    completion_distance_m: float = 0.40
    image_edge_completion_distance_m: float = 0.45
    image_edge_margin_px: int = 2
    near_loss_margin_px: int = 14
    completion_confirmation_frames: int = 2
    near_loss_completion_frames: int = 1
    allow_rgb_only_completion: bool = True
    continuous_follow: bool = False
    continuous_resume_distance_m: float = 0.46
    near_hold_center_tolerance_deg: float = 5.0
    max_forward_speed_mps: float = 0.55
    minimum_creep_speed_mps: float = 0.07
    rgb_only_forward_speed_mps: float = 0.16
    forward_gain: float = 0.9
    search_yaw_rate_rps: float = 0.35
    reacquire_yaw_rate_rps: float = 0.22
    max_yaw_rate_rps: float = 0.8
    yaw_gain: float = 1.8
    align_before_drive_deg: float = 18.0
    max_track_bearing_jump_deg: float = 42.0
    max_track_distance_jump_m: float = 0.9
    max_missed_frames: int = 4

    def __post_init__(self) -> None:
        if self.desired_distance_m <= 0.0:
            raise ValueError("desired_distance_m must be positive")
        if self.completion_distance_m < self.desired_distance_m:
            raise ValueError("completion_distance_m must be >= desired_distance_m")
        if self.completion_confirmation_frames < 1 or self.max_missed_frames < 1:
            raise ValueError("frame counts must be positive")
        if self.continuous_resume_distance_m <= self.completion_distance_m:
            raise ValueError(
                "continuous_resume_distance_m must exceed completion_distance_m"
            )
        if not 0.0 < self.near_hold_center_tolerance_deg < 90.0:
            raise ValueError(
                "near_hold_center_tolerance_deg must be between 0 and 90"
            )


@dataclass(slots=True)
class _ActiveTarget:
    target_id: int
    class_name: str
    observation: TargetObservation
    missed_frames: int = 0
    completion_frames: int = 0
    near_image_edge: bool = False


class GarbageNavigationController:
    """Search, lock, approach, complete, and continue to the next target."""

    def __init__(
        self,
        config: NavigationConfig | None = None,
        planner: NavigationPlanner | None = None,
    ) -> None:
        self.config = config or NavigationConfig()
        self.planner = planner or PassthroughPlanner()
        self._active: _ActiveTarget | None = None
        self._next_target_id = 1
        self._completed_count = 0
        self._continuous_holding = False

    @property
    def completed_count(self) -> int:
        return self._completed_count

    def reset(self) -> None:
        self._active = None
        self._next_target_id = 1
        self._completed_count = 0
        self._continuous_holding = False

    def update(self, frame: NavigationFrame) -> NavigationDecision:
        """Advance the state machine by one perception update."""
        observations = tuple(frame.targets)

        if self._active is None:
            candidate = self._select_new_target(observations)
            if candidate is None:
                return self._decision(
                    VelocityCommand(yaw_rate_rps=self.config.search_yaw_rate_rps),
                    NavigationState.SEARCH,
                    frame,
                )
            self._active = _ActiveTarget(
                target_id=self._next_target_id,
                class_name=candidate.class_name,
                observation=candidate,
            )
            self._next_target_id += 1
        else:
            associated = self._associate_active(observations)
            if associated is None:
                return self._handle_missing_target(frame)
            self._active.observation = associated
            self._active.missed_frames = 0

        return self._drive_active_target(frame)

    def _select_new_target(self, observations: tuple[TargetObservation, ...]) -> TargetObservation | None:
        if not observations:
            return None
        return min(observations, key=self._target_key)

    def _associate_active(self, observations: tuple[TargetObservation, ...]) -> TargetObservation | None:
        assert self._active is not None
        previous = self._active.observation
        candidates = [item for item in observations if item.class_name == self._active.class_name]
        if not candidates:
            return None

        def association_cost(item: TargetObservation) -> float:
            bearing_delta = abs(item.bearing_deg - previous.bearing_deg)
            if item.distance_m is None or previous.distance_m is None:
                distance_delta = 0.0
            else:
                distance_delta = abs(item.distance_m - previous.distance_m)
            return bearing_delta / self.config.max_track_bearing_jump_deg + distance_delta

        candidate = min(candidates, key=association_cost)
        if abs(candidate.bearing_deg - previous.bearing_deg) > self.config.max_track_bearing_jump_deg:
            return None
        if candidate.distance_m is not None and previous.distance_m is not None:
            if abs(candidate.distance_m - previous.distance_m) > self.config.max_track_distance_jump_m:
                return None
        return candidate

    def _handle_missing_target(self, frame: NavigationFrame) -> NavigationDecision:
        assert self._active is not None
        self._active.missed_frames += 1
        previous = self._active.observation
        near_when_lost = (
            self._active.near_image_edge
            or (
                self.config.allow_rgb_only_completion
                and previous.status == "rgb_only_near"
            )
            or (
                previous.distance_m is not None
                and previous.distance_m <= self.config.completion_distance_m
            )
        )
        if (
            self.config.continuous_follow
            and self._active.near_image_edge
            and abs(previous.bearing_deg)
            <= self.config.near_hold_center_tolerance_deg
        ):
            # Final-approach lock: once the currently tracked target was
            # observed close to the image bottom while centered, disappearance
            # is expected as it passes below the body camera.  Preserve the
            # active target and report a zero-velocity APPROACH decision so the
            # downstream gateway can finish its center confirmation instead of
            # switching to another visible object.
            return self._decision(
                VelocityCommand(), NavigationState.APPROACH, frame
            )

        if near_when_lost and self.config.continuous_follow:
            # Other near-field losses retain the original bounded reacquire
            # behavior.  They may still be released after the normal miss
            # budget because they have not satisfied the final-approach lock.
            if self._active.missed_frames <= self.config.max_missed_frames:
                return self._decision(
                    VelocityCommand(), NavigationState.REACQUIRE, frame
                )

        if (
            near_when_lost
            and not self.config.continuous_follow
            and self._active.missed_frames >= self.config.near_loss_completion_frames
        ):
            return self._complete("lost_in_near_field")

        if self._active.missed_frames > self.config.max_missed_frames:
            self._active = None
            self._continuous_holding = False
            candidate = self._select_new_target(tuple(frame.targets))
            if candidate is not None:
                self._active = _ActiveTarget(
                    target_id=self._next_target_id,
                    class_name=candidate.class_name,
                    observation=candidate,
                )
                self._next_target_id += 1
                return self._drive_active_target(frame)
            return self._decision(
                VelocityCommand(yaw_rate_rps=self.config.search_yaw_rate_rps),
                NavigationState.SEARCH,
                frame,
            )

        direction = -1.0 if previous.bearing_deg < 0.0 else 1.0
        return self._decision(
            VelocityCommand(yaw_rate_rps=-direction * self.config.reacquire_yaw_rate_rps),
            NavigationState.REACQUIRE,
            frame,
        )

    def _drive_active_target(self, frame: NavigationFrame) -> NavigationDecision:
        assert self._active is not None
        target = self._active.observation
        if self.config.continuous_follow and self._continuous_holding:
            if (
                target.distance_m is None
                or target.distance_m <= self.config.continuous_resume_distance_m
            ):
                return self._hold_and_center(target, frame)
            self._continuous_holding = False
            self._active.completion_frames = 0

        completion_reason = self._completion_reason(target)
        if completion_reason is not None:
            self._active.completion_frames += 1
            if self.config.continuous_follow:
                if (
                    self._active.completion_frames
                    >= self.config.completion_confirmation_frames
                ):
                    self._continuous_holding = True
                # Stop translating on the first near frame. Rotation remains
                # available to center the object for the arm-camera hand-off.
                return self._hold_and_center(target, frame)
            if self._active.completion_frames >= self.config.completion_confirmation_frames:
                return self._complete(completion_reason)
        else:
            self._active.completion_frames = 0

        bearing_rad = math.radians(target.bearing_deg)
        yaw_rate = self._clip(-self.config.yaw_gain * bearing_rad, self.config.max_yaw_rate_rps)
        if abs(target.bearing_deg) > self.config.align_before_drive_deg:
            return self._decision(
                VelocityCommand(yaw_rate_rps=yaw_rate), NavigationState.ALIGN, frame
            )

        if target.distance_m is None:
            return self._decision(
                VelocityCommand(
                    forward_mps=self.config.rgb_only_forward_speed_mps,
                    yaw_rate_rps=yaw_rate,
                ),
                NavigationState.APPROACH_RGB_ONLY,
                frame,
            )

        distance_error = max(0.0, target.distance_m - self.config.desired_distance_m)
        forward_speed = min(self.config.max_forward_speed_mps, self.config.forward_gain * distance_error)
        if target.distance_m > self.config.completion_distance_m:
            forward_speed = max(self.config.minimum_creep_speed_mps, forward_speed)
        return self._decision(
            VelocityCommand(forward_mps=forward_speed, yaw_rate_rps=yaw_rate),
            NavigationState.APPROACH,
            frame,
        )

    def _hold_and_center(
        self, target: TargetObservation, frame: NavigationFrame
    ) -> NavigationDecision:
        """Hold translation near a target while correcting its bearing."""
        if abs(target.bearing_deg) <= self.config.near_hold_center_tolerance_deg:
            return self._decision(
                VelocityCommand(), NavigationState.APPROACH, frame
            )
        yaw_rate = self._clip(
            -self.config.yaw_gain * math.radians(target.bearing_deg),
            self.config.max_yaw_rate_rps,
        )
        return self._decision(
            VelocityCommand(yaw_rate_rps=yaw_rate), NavigationState.ALIGN, frame
        )

    def _completion_reason(self, target: TargetObservation) -> str | None:
        # Record bottom-edge proximity before any early completion return.
        # This lets a close target that subsequently leaves through the image
        # bottom remain locked for the final hand-off approach.
        margin = target.bottom_margin_px
        if margin is not None:
            if (
                margin <= self.config.near_loss_margin_px
                and target.distance_m is not None
                and target.distance_m <= self.config.image_edge_completion_distance_m
            ):
                self._active.near_image_edge = True

        if target.distance_m is not None and target.distance_m <= self.config.completion_distance_m:
            return "distance_reached"
        if self.config.allow_rgb_only_completion and target.status == "rgb_only_near":
            return "rgb_only_near"
        if margin is not None:
            if (
                margin <= self.config.image_edge_margin_px
                and target.distance_m is not None
                and target.distance_m <= self.config.image_edge_completion_distance_m
            ):
                return "image_edge_guard"
        return None

    def _complete(self, reason: str) -> NavigationDecision:
        assert self._active is not None
        target = self._active
        completion = CompletionEvent(
            target_id=target.target_id,
            class_name=target.class_name,
            reason=reason,
            distance_m=target.observation.distance_m,
        )
        self._completed_count += 1
        self._active = None
        return NavigationDecision(
            command=VelocityCommand(),
            state=NavigationState.COMPLETED,
            active_target_id=None,
            active_target_class=None,
            completion=completion,
            completed_count=self._completed_count,
        )

    def _decision(
        self,
        command: VelocityCommand,
        state: NavigationState,
        frame: NavigationFrame,
    ) -> NavigationDecision:
        target = self._active.observation if self._active else None
        command = self.planner.plan(
            frame=frame,
            target=target,
            state=state,
            desired_command=command,
        )
        return NavigationDecision(
            command=command,
            state=state,
            active_target_id=self._active.target_id if self._active else None,
            active_target_class=self._active.class_name if self._active else None,
            completion=None,
            completed_count=self._completed_count,
        )

    @staticmethod
    def _target_key(item: TargetObservation) -> tuple[float, float, float]:
        return (
            float("inf") if item.distance_m is None else item.distance_m,
            -float(item.mask_pixels),
            -item.confidence,
        )

    @staticmethod
    def _clip(value: float, limit: float) -> float:
        return max(-limit, min(limit, value))
