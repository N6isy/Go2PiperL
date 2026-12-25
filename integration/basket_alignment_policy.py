"""Pure policy for smooth yellow-basket visual servoing.

The policy intentionally follows the same control shape as the proven yellow
cube approach: every fresh perception frame produces a velocity command. It
does not insert a STOPMOVE/settle/sample cycle between commands.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import math

import numpy as np

from basket_rgbd_detector import BasketObservation


@dataclass(frozen=True, slots=True)
class BasketAlignmentConfig:
    success_max_depth_m: float = 0.24
    success_max_bearing_deg: float = 180.0
    emergency_stop_depth_m: float = 0.18
    # A short rolling median rejects isolated depth pixels without forcing the
    # robot to stop for a stationary eight-frame sample after every movement.
    stable_frames: int = 3
    align_before_drive_deg: float = 12.0
    maximum_forward_mps: float = 0.05
    minimum_forward_mps: float = 0.018
    forward_gain: float = 0.45
    maximum_yaw_rate_rps: float = 0.10
    yaw_gain: float = 0.80
    forward_slew_per_frame_mps: float = 0.015
    yaw_slew_per_frame_rps: float = 0.04
    # A verified full basket may later be cropped by the image edge while
    # approaching. Bound how long and how far that weaker cue may be tracked.
    max_tracked_edge_frames: int = 20
    tracked_edge_min_width_fraction: float = 0.60
    tracked_edge_max_depth_step_m: float = 0.10
    tracked_edge_max_bearing_change_deg: float = 10.0


@dataclass(frozen=True, slots=True)
class BasketAlignmentDecision:
    state: str
    forward_mps: float
    yaw_rate_rps: float
    stable_count: int
    aligned: bool
    reason: str
    control_depth_m: float | None = None
    control_bearing_deg: float | None = None


class MapStagingEdgeReacquirer:
    """Bounded partial-basket servo after reaching the fixed map staging pose.

    A broad, stable edge can command turn-only motion first. It can then
    command a short, slow straight approach without ever requiring the full
    basket in-frame. This is opt-in at the map-to-visual handoff only.
    """

    MAX_FORWARD_PROGRESS_M = 0.35
    MAX_PLANAR_DISPLACEMENT_M = 0.50
    MAX_POSITION_STEP_M = 0.15

    def __init__(
        self,
        success_depth_m: float = 0.24,
        stop_bearing_deg: float = 180.0,
        minimum_edge_width_fraction: float = 0.35,
        turn_rate_rps: float = 0.08,
        max_usable_depth_m: float = 0.85,
        max_forward_progress_m: float | None = None,
        max_planar_displacement_m: float | None = None,
    ) -> None:
        self.success_depth_m = success_depth_m
        self.stop_bearing_deg = stop_bearing_deg
        self.minimum_edge_width_fraction = minimum_edge_width_fraction
        self.turn_rate_rps = max(0.05, abs(float(turn_rate_rps)))
        self.max_usable_depth_m = float(max_usable_depth_m)
        self.max_forward_progress_m = (
            self.MAX_FORWARD_PROGRESS_M
            if max_forward_progress_m is None
            else float(max_forward_progress_m)
        )
        self.max_planar_displacement_m = (
            self.MAX_PLANAR_DISPLACEMENT_M
            if max_planar_displacement_m is None
            else float(max_planar_displacement_m)
        )
        self.finished = False
        self.initial_yaw_rad: float | None = None
        self.side: int | None = None
        self.streak = 0
        self.complete_streak = 0
        self.partial_approach = False
        self.approach_start_xy: tuple[float, float] | None = None
        self.approach_start_yaw_rad: float | None = None
        self.forward_progress_m = 0.0
        self.planar_displacement_m = 0.0
        self.previous_position_xy: tuple[float, float] | None = None
        self.travel_fault: str | None = None
        self.closest_front_depth_m: float | None = None
        self.previous_depth_m: float | None = None
        self.previous_bearing_deg: float | None = None

    @staticmethod
    def _hold(reason: str) -> BasketAlignmentDecision:
        return BasketAlignmentDecision("hold", 0.0, 0.0, 0, False, reason)

    def _begin_approach(self, position_xy, yaw_rad, depth_m) -> None:
        if self.approach_start_xy is None:
            self.approach_start_xy = tuple(position_xy)
            self.approach_start_yaw_rad = yaw_rad
            self.previous_position_xy = tuple(position_xy)
            self.closest_front_depth_m = depth_m

    def _update_travel(self, position_xy, yaw_rad):
        """Separate forward progress from displacement, without discarding either.

        Projection uses the heading when translation FIRST started, not the
        current cropped centroid or a new heading after every correction.
        Its high-water mark prevents reversing/reacquiring from renewing the
        forward budget. A separate planar bound still supervises all movement.
        """
        if self.approach_start_xy is None:
            return None
        if self.approach_start_yaw_rad is None:
            self.travel_fault = "partial-view approach heading anchor unavailable"
        elif not all(math.isfinite(v) for v in (*position_xy, yaw_rad)):
            self.travel_fault = "partial-view position or heading feedback invalid"
        else:
            if (self.previous_position_xy is not None
                    and math.dist(position_xy, self.previous_position_xy)
                    > self.MAX_POSITION_STEP_M):
                self.travel_fault = "partial-view position feedback jumped more than 0.15 m"
            self.previous_position_xy = tuple(position_xy)
            dx = position_xy[0] - self.approach_start_xy[0]
            dy = position_xy[1] - self.approach_start_xy[1]
            forward = (dx * math.cos(self.approach_start_yaw_rad)
                       + dy * math.sin(self.approach_start_yaw_rad))
            self.forward_progress_m = max(self.forward_progress_m, forward)
            self.planar_displacement_m = math.hypot(dx, dy)
            if self.planar_displacement_m >= self.max_planar_displacement_m:
                self.travel_fault = f"{self.max_planar_displacement_m:.2f} m partial-view planar displacement limit reached"
            elif forward < -0.03:
                self.travel_fault = "partial-view approach moved backward more than 0.03 m"
        if self.travel_fault is not None:
            return BasketAlignmentDecision(
                "blocked", 0.0, 0.0, self.streak, False, self.travel_fault,
            )
        return None

    def rearm_after_search(self) -> None:
        """Reconfirm the cue after yaw search, without replenishing travel budgets."""
        self.finished = False
        self.side = None
        self.streak = 0
        self.complete_streak = 0
        self.partial_approach = False
        self.previous_depth_m = None
        self.previous_bearing_deg = None
        # Keep heading/position anchors, travel high-water mark/fault and depth:
        # reacquisition must not authorize another 0.35 m or another 30 degrees.

    def update(
        self,
        observation: BasketObservation | None,
        yaw_rad: float,
        position_xy: tuple[float, float],
    ) -> BasketAlignmentDecision | None:
        travel_decision = self._update_travel(position_xy, yaw_rad)
        if travel_decision is not None:
            return travel_decision
        if self.finished:
            if observation is None or not observation.narrow_side_fragment:
                return None
            # Full-view handoff is not a permanent ban on partial-view servo.
            # As we approach, a previously complete basket inevitably clips.
            # Reconfirm that edge while retaining the original travel/yaw
            # anchors and closest-depth floor; never replenish the budgets.
            self.rearm_after_search()
        if observation is not None and not observation.narrow_side_fragment:
            self.complete_streak += 1
            if self.complete_streak >= 3:
                self.finished = True
                return None
            return self._hold("confirming complete basket view before forward motion")
        self.complete_streak = 0
        if observation is None or not all(math.isfinite(value) for value in (
            yaw_rad, *position_xy
        )):
            self.streak = 0
            return self._hold("waiting for a fresh yellow edge and heading")

        x1, y1, x2, y2 = observation.bbox_xyxy
        height, width = observation.mask.shape
        side = 1 if x2 >= width - 2 else -1
        width_fraction = (x2 - x1) / width
        # A clipped box centroid is biased towards the visible half. Once
        # the verified basket covers the central corridor at close range,
        # use depth-only straight servo instead of chasing that centroid.
        central_close = (
            width_fraction >= 0.70 and x1 <= width * 0.30
            and x2 >= width * 0.70
            and observation.near_depth_m <= 0.45
            and abs(observation.bearing_deg) <= 12.0
            and float(observation.mask[:, int(width*.40):int(width*.60)].mean()) >= 0.20
        )
        usable = (
            observation.confidence >= 0.70
            and 0.18 < observation.near_depth_m <= self.max_usable_depth_m
            and observation.safety_depth_m > 0.18
            and width_fraction >= self.minimum_edge_width_fraction
            and (y2 - y1) / height >= 0.40
            and (side * observation.bearing_deg >= 0.0 or central_close)
            and all(math.isfinite(value) for value in (
                observation.near_depth_m,
                observation.safety_depth_m,
                observation.bearing_deg,
            ))
        )
        if not usable or (self.side is not None and self.side != side):
            self.streak = 0
            return self._hold("cropped edge does not satisfy bounded turn gate")

        if self.previous_depth_m is not None and (
            abs(observation.near_depth_m - self.previous_depth_m) > 0.10
            or abs(observation.bearing_deg - self.previous_bearing_deg) > 10.0
        ):
            self.streak = 0
            return self._hold("cropped edge depth or bearing jumped")
        self.previous_depth_m = observation.near_depth_m
        self.previous_bearing_deg = observation.bearing_deg

        if self.initial_yaw_rad is None:
            self.initial_yaw_rad = yaw_rad
            self.side = side
        delta = math.atan2(
            math.sin(yaw_rad - self.initial_yaw_rad),
            math.cos(yaw_rad - self.initial_yaw_rad),
        )
        turn_sign = -side  # image-right => clockwise/right on Go2
        # A straight approach can produce a little yaw drift even though no
        # turn was commanded. Do not mistake that for a wrong-way turn when
        # the partial target later needs to be re-centred.
        if self.approach_start_xy is None and delta * turn_sign < -math.radians(3.0):
            return self._hold("cropped-edge turn moved in the wrong direction")

        self.streak += 1
        if self.streak < 3:
            return self._hold("confirming cropped yellow edge before turn-only reacquisition")

        if central_close:
            self.partial_approach = True
            self._begin_approach(position_xy, yaw_rad, observation.near_depth_m)
            if observation.near_depth_m > self.closest_front_depth_m + 0.04:
                return BasketAlignmentDecision(
                    "blocked", 0.0, 0.0, self.streak, False,
                    "central front-edge depth moved inward; refusing further approach",
                )
            self.closest_front_depth_m = min(
                self.closest_front_depth_m, observation.near_depth_m
            )
            if observation.near_depth_m <= self.success_depth_m:
                return BasketAlignmentDecision(
                    "aligned", 0.0, 0.0, self.streak, True,
                    "central close basket front-edge reached; clipped centroid ignored",
                    self.closest_front_depth_m, observation.bearing_deg,
                )
            if self.closest_front_depth_m <= self.success_depth_m:
                return self._hold("front-edge reached previously; refusing inward depth switch")
            if self.forward_progress_m >= self.max_forward_progress_m:
                return BasketAlignmentDecision(
                    "blocked", 0.0, 0.0, self.streak, False,
                    f"{self.max_forward_progress_m:.2f} m central partial-view forward limit reached",
                )
            return BasketAlignmentDecision(
                "approach_partial", 0.018, 0.0, self.streak, False,
                "central close basket; depth-only straight approach, cropped centroid ignored",
                self.closest_front_depth_m, observation.bearing_deg,
            )

        # If the region slides back towards one edge during the approach,
        # stop forwarding and resume turn-only correction. Keep the original
        # odometry anchor: repeated corrections must not reset travel budget.
        if self.partial_approach and (
            width_fraction < 0.60 or abs(observation.bearing_deg) > 12.0
            or (min(self.closest_front_depth_m, observation.near_depth_m)
                <= self.success_depth_m
                and abs(observation.bearing_deg) > self.stop_bearing_deg)
        ):
            self.partial_approach = False

        # Once the near-side yellow region covers the optical centre, its
        # clipped centroid is no longer a reliable heading error. Approach
        # straight and slowly, tracking the nearest front depth instead.
        if (
            not self.partial_approach
            and width_fraction >= 0.60
            and abs(observation.bearing_deg) <= 12.0
            and not (observation.near_depth_m <= self.success_depth_m
                     and abs(observation.bearing_deg) > self.stop_bearing_deg)
        ):
            self.partial_approach = True
            self._begin_approach(position_xy, yaw_rad, observation.near_depth_m)

        if self.partial_approach:
            self.closest_front_depth_m = min(
                self.closest_front_depth_m, observation.near_depth_m
            )
            if (self.closest_front_depth_m <= self.success_depth_m
                and abs(observation.bearing_deg) <= self.stop_bearing_deg):
                return BasketAlignmentDecision(
                    "aligned", 0.0, 0.0, self.streak, True,
                    "partial basket front-edge depth reached; stop latched",
                    self.closest_front_depth_m, observation.bearing_deg,
                )
            if self.forward_progress_m >= self.max_forward_progress_m:
                if abs(observation.bearing_deg) <= self.stop_bearing_deg:
                    return self._hold(f"{self.max_forward_progress_m:.2f} m partial-view forward limit reached; heading aligned")
                # Translation budget is not a rotation budget. Preserve the
                # anchor, stop forwarding, and permit bounded turn correction.
                self.partial_approach = False
            else:
                return BasketAlignmentDecision(
                    "approach_partial", 0.018, 0.0, self.streak, False,
                    "broad partial basket; slow straight front-edge approach",
                    self.closest_front_depth_m, observation.bearing_deg,
                )
        if abs(delta) >= math.radians(30.0):
            return BasketAlignmentDecision(
                "blocked", 0.0, 0.0, self.streak, False,
                "30 degree cropped-edge turn limit reached",
            )
        return BasketAlignmentDecision(
            "turn_reacquire", 0.0, turn_sign * self.turn_rate_rps,
            self.streak, False, "turning to centre the partial basket region",
            observation.near_depth_m, observation.bearing_deg,
        )


class BasketAlignmentPolicy:
    """Continuously center and approach a depth-verified yellow basket.

    Positive camera bearing means the target is to image-right. Unitree's
    positive yaw command turns left, hence the deliberate negative yaw sign.
    The bounding-box bottom is never used as a completion condition.
    """

    def __init__(self, config: BasketAlignmentConfig | None = None) -> None:
        self.config = config or BasketAlignmentConfig()
        self.stable_count = 0
        self._history: deque[tuple[float, float]] = deque(
            maxlen=max(self.config.stable_frames, 1)
        )
        self._tracked_front_depth_m: float | None = None
        self._approach_started = False
        self._arrival_latched = False
        self._last_forward_mps = 0.0
        self._last_yaw_rate_rps = 0.0
        self._basket_locked = False
        self._last_complete_bearing_deg: float | None = None
        self._tracked_edge_frames = 0

    def reset(self) -> None:
        self.stable_count = 0
        self._history.clear()
        self._tracked_front_depth_m = None
        self._approach_started = False
        self._arrival_latched = False
        self._last_forward_mps = 0.0
        self._last_yaw_rate_rps = 0.0
        self._basket_locked = False
        self._last_complete_bearing_deg = None
        self._tracked_edge_frames = 0

    def refresh_for_stationary_verify(self) -> None:
        """50Hz 里程计提前到站并完成锁腿->平衡站立静站后，清空运动期旧远距样本以采集纯静止实测深度。"""
        self.stable_count = 0
        self._history.clear()
        self._last_forward_mps = 0.0
        self._last_yaw_rate_rps = 0.0
        self._tracked_front_depth_m = None

    @staticmethod
    def _clamp(value: float, low: float, high: float) -> float:
        return max(low, min(high, value))

    @staticmethod
    def _slew(previous: float, target: float, maximum_step: float) -> float:
        return previous + max(
            -maximum_step, min(maximum_step, target - previous)
        )

    def _zero(
        self,
        state: str,
        reason: str,
        *,
        aligned: bool = False,
        control_depth_m: float | None = None,
        control_bearing_deg: float | None = None,
    ) -> BasketAlignmentDecision:
        # A safety/final hold must take effect immediately; it is deliberately
        # not slew-limited.
        self._last_forward_mps = 0.0
        self._last_yaw_rate_rps = 0.0
        return BasketAlignmentDecision(
            state,
            0.0,
            0.0,
            self.stable_count,
            aligned,
            reason,
            control_depth_m,
            control_bearing_deg,
        )

    def _moving(
        self,
        state: str,
        forward_target: float,
        yaw_target: float,
        reason: str,
        control_depth_m: float,
        control_bearing_deg: float,
    ) -> BasketAlignmentDecision:
        config = self.config
        forward = self._slew(
            self._last_forward_mps,
            forward_target,
            config.forward_slew_per_frame_mps,
        )
        yaw = self._slew(
            self._last_yaw_rate_rps,
            yaw_target,
            config.yaw_slew_per_frame_rps,
        )
        self._last_forward_mps = forward
        self._last_yaw_rate_rps = yaw
        return BasketAlignmentDecision(
            state,
            forward,
            yaw,
            self.stable_count,
            False,
            reason,
            control_depth_m,
            control_bearing_deg,
        )

    def update(
        self, observation: BasketObservation | None
    ) -> BasketAlignmentDecision:
        config = self.config
        if observation is None:
            self.reset()
            return self._zero("hold", "no depth-verified yellow basket")
        if not all(
            math.isfinite(value)
            for value in (
                observation.near_depth_m,
                observation.safety_depth_m,
                observation.bearing_deg,
            )
        ):
            self.reset()
            return self._zero("hold", "non-finite observation")

        # The raw robust 5th percentile is an immediate collision guard. It
        # precedes filtering and every motion decision.
        if observation.safety_depth_m <= config.emergency_stop_depth_m:
            self.reset()
            return self._zero("hold", "emergency minimum depth reached")

        tracked_edge = observation.narrow_side_fragment
        if tracked_edge:
            x1, _, x2, _ = observation.bbox_xyxy
            width_fraction = (x2 - x1) / max(observation.mask.shape[1], 1)
            reference_depth = self._tracked_front_depth_m
            continuity_ok = (
                self._basket_locked
                and self._approach_started
                and self._last_complete_bearing_deg is not None
                and reference_depth is not None
                and width_fraction >= config.tracked_edge_min_width_fraction
                and abs(observation.near_depth_m - reference_depth)
                <= config.tracked_edge_max_depth_step_m
                and abs(observation.bearing_deg - self._last_complete_bearing_deg)
                <= config.tracked_edge_max_bearing_change_deg
                and self._tracked_edge_frames < config.max_tracked_edge_frames
            )
            if not continuity_ok:
                self.reset()
                return self._zero(
                    "hold", "yellow edge cue is not continuous with a verified full basket"
                )
            self._tracked_edge_frames += 1
        else:
            self._tracked_edge_frames = 0
            self._last_complete_bearing_deg = observation.bearing_deg

        self._history.append(
            (observation.near_depth_m, observation.bearing_deg)
        )
        self.stable_count = len(self._history)
        if len(self._history) < self._history.maxlen:
            return self._zero(
                "acquire", "collecting initial rolling RGB-D samples"
            )
        if not tracked_edge:
            self._basket_locked = True

        depths = np.asarray([item[0] for item in self._history], dtype=float)
        bearings = np.asarray([item[1] for item in self._history], dtype=float)
        depth = float(np.median(depths))
        bearing_error = float(np.median(bearings))

        # Once forward approach has begun, the physical front edge cannot move
        # farther away while Go2 is only advancing.  A larger raw percentile is
        # therefore a mask/surface switch (usually front rim -> inner wall), not
        # permission to accelerate.  Keep the closest robust three-frame value
        # until target loss starts a new acquisition.
        if self._tracked_front_depth_m is None or not self._approach_started:
            self._tracked_front_depth_m = depth
        else:
            self._tracked_front_depth_m = min(
                self._tracked_front_depth_m, depth
            )
        control_depth = self._tracked_front_depth_m

        # Distance owns the final stop.  At this range the basket fills the
        # image, so its colour centroid is not a meaningful docking angle.
        # Latch success on the first robust arrival and never resume motion in
        # this run even if later pixels belong to the basket's inner wall.
        if self._arrival_latched or (
            control_depth <= config.success_max_depth_m
            and abs(bearing_error) <= config.success_max_bearing_deg
        ):
            self._arrival_latched = True
            return self._zero(
                "aligned",
                "front-edge distance reached; final stop latched",
                aligned=True,
                control_depth_m=control_depth,
                control_bearing_deg=bearing_error,
            )

        if control_depth <= config.success_max_depth_m:
            yaw_target = self._clamp(
                -config.yaw_gain * math.radians(bearing_error),
                -config.maximum_yaw_rate_rps,
                config.maximum_yaw_rate_rps,
            )
            return self._moving(
                "turn", 0.0, yaw_target,
                "front edge is close; correcting heading before final stop",
                control_depth, bearing_error,
            )

        if tracked_edge:
            # The centroid of a cropped basket is not an alignment signal.
            # Continue slowly and straight only while depth remains coherent.
            # Enforce the lower speed immediately: a slew-limited deceleration
            # could leave the first cropped frame moving faster than this cap.
            forward = min(config.minimum_forward_mps, config.maximum_forward_mps)
            self._last_forward_mps = forward
            self._last_yaw_rate_rps = 0.0
            return BasketAlignmentDecision(
                "approach",
                forward,
                0.0,
                self.stable_count,
                False,
                "tracking previously verified basket edge; straight low-speed approach",
                control_depth,
                bearing_error,
            )

        yaw_target = self._clamp(
            -config.yaw_gain * math.radians(bearing_error),
            -config.maximum_yaw_rate_rps,
            config.maximum_yaw_rate_rps,
        )
        if abs(bearing_error) > config.align_before_drive_deg:
            return self._moving(
                "turn",
                0.0,
                yaw_target,
                "continuous turn until basket enters the drive corridor",
                control_depth,
                bearing_error,
            )

        self._approach_started = True
        distance_error = max(
            0.0, control_depth - config.success_max_depth_m
        )
        forward_target = self._clamp(
            config.forward_gain * distance_error,
            config.minimum_forward_mps,
            config.maximum_forward_mps,
        )
        return self._moving(
            "approach",
            forward_target,
            yaw_target,
            "continuous RGB-D approach with bearing correction",
            control_depth,
            bearing_error,
        )
