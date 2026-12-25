"""One bounded reverse to recover a basket view that is too close to use.

This policy does not publish motion. The caller must supply fresh rear laser
clearance and Sport odometry on every update while reversing.
"""

from __future__ import annotations

from dataclasses import dataclass
import math

from basket_alignment_policy import BasketAlignmentDecision
from basket_rgbd_detector import BasketObservation


def parking_arrival_valid(observation, decision, minimum_depth_m, maximum_depth_m):
    """A raw rebound cannot turn an over-close tracked front edge into success."""
    return bool(observation is not None and decision.aligned
                and decision.control_depth_m is not None
                and all(math.isfinite(v) for v in (observation.near_depth_m,
                                                  decision.control_depth_m))
                and observation.near_depth_m >= minimum_depth_m
                and minimum_depth_m <= decision.control_depth_m <= maximum_depth_m)


@dataclass(frozen=True, slots=True)
class BasketReverseConfig:
    distance_m: float = 0.15
    speed_mps: float = 0.04
    trigger_near_depth_m: float = 0.40
    rear_margin_m: float = 0.30
    initial_hold_frames: int = 4
    missing_depth_frames: int = 8
    timeout_s: float = 7.0
    max_lateral_drift_m: float = 0.06
    max_yaw_drift_deg: float = 7.0
    # Optional parking band, enabled by the docking runner. Old view recovery
    # remains available, but both uses share ONE reverse-distance budget.
    minimum_arrival_depth_m: float | None = None
    restore_depth_m: float | None = None
    stand_off_confirm_frames: int = 3
    allow_view_recovery: bool = True


class BasketReverseRecovery:
    """Recover once, then leave success/failure to the normal dock controller."""

    def __init__(self, config: BasketReverseConfig | None = None) -> None:
        self.config = config or BasketReverseConfig()
        self.hold_frames = 0
        self.active = False
        self.completed = False
        self.failure: str | None = None
        self.start_xy: tuple[float, float] | None = None
        self.start_yaw: float | None = None
        self.start_time: float | None = None
        self.stand_off = False
        self.depth_confirm_frames = 0
        self.last_retreat_depth_m: float | None = None
        self.stand_off_required = False
        self.stand_off_reference_depth_m: float | None = None
        self.required_retreat_m = 0.
        low, target = self.config.minimum_arrival_depth_m, self.config.restore_depth_m
        if (low is None) != (target is None) or (low is not None and
                (not all(math.isfinite(v) for v in (low, target)) or not 0 < low < target)):
            raise ValueError('invalid basket parking band')

    def reference_depth_estimate(self, position_xy) -> float | None:
        """Diagnostic/stop guard only, not a substituted camera measurement."""
        if (self.start_xy is None or self.start_yaw is None
                or self.stand_off_reference_depth_m is None or position_xy is None
                or not all(math.isfinite(v) for v in position_xy)):
            return None
        dx,dy = (position_xy[i]-self.start_xy[i] for i in (0,1))
        backward = -(math.cos(self.start_yaw)*dx+math.sin(self.start_yaw)*dy)
        return self.stand_off_reference_depth_m+backward

    def requires_stand_off(self, observation: BasketObservation | None,
                          normal=None, position_xy=None) -> bool:
        low = self.config.minimum_arrival_depth_m
        if low is None:
            return False
        if self.stand_off_required and not self.completed:
            return True
        depths = [observation.near_depth_m if observation is not None else None,
                  normal.control_depth_m if normal is not None else None]
        if self.completed and self.stand_off:
            # Keep the old front-edge reference as a STOP guard after recovery;
            # driving forward towards an inner-wall reading cannot erase it.
            estimate = self.reference_depth_estimate(position_xy)
            if estimate is None:
                return True  # Missing reference feedback is not arrival evidence.
            depths.append(estimate)
        return any(v is not None and math.isfinite(v) and v < low for v in depths)

    @staticmethod
    def _verified_retreat_cue(observation: BasketObservation | None) -> bool:
        if observation is None or not all(math.isfinite(v) for v in
                (observation.near_depth_m, observation.safety_depth_m, observation.confidence)):
            return False
        if min(observation.near_depth_m, observation.safety_depth_m) <= 0 or observation.confidence < .70:
            return False
        if observation.narrow_side_fragment:
            x1, y1, x2, y2 = observation.bbox_xyxy
            height, width = observation.mask.shape
            return (x2-x1)/width >= .35 and (y2-y1)/height >= .40
        return True

    @staticmethod
    def _hold(reason: str) -> BasketAlignmentDecision:
        return BasketAlignmentDecision("hold", 0.0, 0.0, 0, False, reason)

    def update(
        self,
        observation: BasketObservation | None,
        normal: BasketAlignmentDecision,
        position_xy: tuple[float, float] | None,
        yaw_rad: float | None,
        rear_clearance_m: float | None,
        now: float,
    ) -> BasketAlignmentDecision | None:
        too_close = self.requires_stand_off(observation, normal, position_xy)
        if not math.isfinite(now):
            self.failure = 'reverse stopped: non-finite time feedback'
            return self._hold(self.failure)
        if self.failure:
            return self._hold(self.failure)
        if self.completed and self.stand_off and self.reference_depth_estimate(position_xy) is None:
            self.failure = 'parking reference pose unavailable after reverse; no drop permitted'
            return self._hold(self.failure)
        if self.completed and too_close:
            self.failure = 'parking depth too close after reverse budget was used; no drop permitted'
            return self._hold(self.failure)
        if self.completed:
            return None

        if not self.active:
            # A too-close arrival MUST override normal.aligned and yaw search.
            # Only a verified basket permits retreat; unidentified close pixels
            # hold/fail instead of authorizing backward movement.
            if too_close and not self._verified_retreat_cue(observation):
                self.failure = 'parking depth too close but basket cue is unverified; no drop permitted'
                return self._hold(self.failure)
            if too_close:
                self.stand_off_required = True
                depths = [observation.near_depth_m]
                if normal.control_depth_m is not None and math.isfinite(normal.control_depth_m):
                    depths.append(normal.control_depth_m)
                if self.stand_off_reference_depth_m is not None:
                    depths.append(self.stand_off_reference_depth_m)
                self.stand_off_reference_depth_m = min(depths)
            if not too_close and not self.config.allow_view_recovery:
                self.hold_frames = 0
                return None
            close_fragment = (
                observation is not None
                and observation.narrow_side_fragment
                and math.isfinite(observation.near_depth_m)
                and observation.near_depth_m <= self.config.trigger_near_depth_m
            )
            depth_missing = observation is None
            close_turn = (
                observation is not None
                and normal.state == "turn"
                and math.isfinite(observation.near_depth_m)
                and observation.near_depth_m <= self.config.trigger_near_depth_m
            )
            unusable_view = normal.state == "hold" and normal.control_depth_m is None
            if not (too_close or (unusable_view and (close_fragment or depth_missing)) or close_turn):
                self.hold_frames = 0
                return None
            self.hold_frames += 1
            required = (
                self.config.stand_off_confirm_frames if too_close else
                self.config.initial_hold_frames if close_fragment or close_turn
                else self.config.missing_depth_frames
            )
            if self.hold_frames < required:
                return self._hold('basket too close; confirming before bounded retreat') if too_close else None
            if not self._inputs_valid(position_xy, yaw_rad, rear_clearance_m):
                self.failure = "cannot reverse: fresh Sport odometry or rear laser clearance unavailable"
                return self._hold(self.failure)
            if rear_clearance_m <= self.config.distance_m + self.config.rear_margin_m:
                self.failure = "cannot reverse: rear corridor is not clear"
                return self._hold(self.failure)
            self.active = True
            self.start_xy = position_xy
            self.start_yaw = yaw_rad
            self.start_time = now
            self.stand_off = too_close
            if self.stand_off:
                self.last_retreat_depth_m = observation.near_depth_m
                self.required_retreat_m = max(.01, self.config.restore_depth_m-
                                             self.stand_off_reference_depth_m)

        elif (not self.stand_off and observation is not None
              and not observation.narrow_side_fragment and normal.aligned
              and not too_close):
            self.active = False
            self.completed = True
            return self._hold("full basket view recovered during reverse; stopping to verify")

        if not self._inputs_valid(position_xy, yaw_rad, rear_clearance_m):
            self.failure = "reverse stopped: Sport odometry or rear laser clearance lost"
            return self._hold(self.failure)

        assert self.start_xy is not None
        assert self.start_yaw is not None
        assert self.start_time is not None
        dx = position_xy[0] - self.start_xy[0]
        dy = position_xy[1] - self.start_xy[1]
        forward = math.cos(self.start_yaw) * dx + math.sin(self.start_yaw) * dy
        lateral = -math.sin(self.start_yaw) * dx + math.cos(self.start_yaw) * dy
        yaw_error = math.atan2(
            math.sin(yaw_rad - self.start_yaw),
            math.cos(yaw_rad - self.start_yaw),
        )
        progress = -forward
        if (
            now - self.start_time > self.config.timeout_s
            or progress < -0.03
            or abs(lateral) > self.config.max_lateral_drift_m
            or abs(math.degrees(yaw_error)) > self.config.max_yaw_drift_deg
        ):
            self.failure = "reverse stopped: timeout or odometry drift"
            return self._hold(self.failure)
        if self.stand_off:
            if not self._verified_retreat_cue(observation):
                self.depth_confirm_frames = 0
                return self._hold('retreat paused: waiting for verified basket depth')
            if abs(observation.near_depth_m-self.last_retreat_depth_m) > .10:
                self.failure = 'reverse stopped: front-edge depth jumped; no drop permitted'
                return self._hold(self.failure)
            self.last_retreat_depth_m = observation.near_depth_m
            if (observation.near_depth_m >= self.config.restore_depth_m
                    and progress >= self.required_retreat_m):
                # Stop immediately on first target sample; confirm while
                # stationary, never continue backing up for the next samples.
                self.depth_confirm_frames += 1
                if self.depth_confirm_frames >= self.config.stand_off_confirm_frames:
                    self.active = False
                    self.completed = True
                    self.stand_off_required = False
                    return self._hold('parking distance restored; stopping to reverify docking')
                return self._hold('parking distance restored; confirming stationary depth')
            self.depth_confirm_frames = 0
        if progress >= self.config.distance_m:
            if self.stand_off:
                self.failure = 'reverse limit reached without restoring parking depth; no drop permitted'
                return self._hold(self.failure)
            self.active = False
            self.completed = True
            return self._hold(f"bounded reverse complete: {progress:.3f} m; reacquiring basket")
        remaining = self.config.distance_m - max(progress, 0.0)
        if rear_clearance_m <= remaining + self.config.rear_margin_m:
            self.failure = "reverse stopped: rear corridor became too close"
            return self._hold(self.failure)
        if math.hypot(dx, dy) >= self.config.distance_m:
            self.failure = 'reverse stopped: planar distance budget reached'
            return self._hold(self.failure)
        return BasketAlignmentDecision(
            "reverse_reacquire", -self.config.speed_mps, 0.0, 0, False,
            f"bounded reverse {progress:.3f}/{self.config.distance_m:.3f} m "
            + ('to restore parking distance' if self.stand_off else 'to recover basket view'),
        )

    @staticmethod
    def _inputs_valid(
        position_xy: tuple[float, float] | None,
        yaw_rad: float | None,
        rear_clearance_m: float | None,
    ) -> bool:
        return (
            position_xy is not None
            and yaw_rad is not None
            and rear_clearance_m is not None
            and all(math.isfinite(value) for value in (*position_xy, yaw_rad, rear_clearance_m))
        )
