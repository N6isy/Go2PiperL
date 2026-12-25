"""Interface-independent safety supervision for navigation decisions."""

from __future__ import annotations

import math
import threading
import time
from dataclasses import dataclass

from go2_navigation import NavigationDecision, VelocityCommand


@dataclass(frozen=True, slots=True)
class SafetyConfig:
    """Safety limits for the integration output, in SI units."""

    max_abs_forward_mps: float = 0.60
    max_abs_lateral_mps: float = 0.60
    max_abs_yaw_rate_rps: float = 0.90
    perception_timeout_s: float = 2.0

    def __post_init__(self) -> None:
        positive_values = (
            self.max_abs_forward_mps,
            self.max_abs_yaw_rate_rps,
            self.perception_timeout_s,
        )
        if not all(
            math.isfinite(value) and value > 0.0 for value in positive_values
        ):
            raise ValueError(
                "forward/yaw limits and timeout must be finite and positive"
            )
        if not (
            math.isfinite(self.max_abs_lateral_mps)
            and self.max_abs_lateral_mps >= 0.0
        ):
            raise ValueError("lateral limit must be finite and non-negative")


@dataclass(frozen=True, slots=True)
class SupervisedCommand:
    """A navigation decision after safety validation."""

    command: VelocityCommand
    raw_command: VelocityCommand
    navigation_state: str
    active_target_id: int | None
    active_target_class: str | None
    completed_count: int
    completion: dict[str, object] | None
    stop_requested: bool
    stop_reason: str | None
    safety_latched: bool
    limited: bool

    def to_dict(self) -> dict[str, object]:
        return {
            "navigation_state": self.navigation_state,
            "active_target_id": self.active_target_id,
            "active_target_class": self.active_target_class,
            "completed_count": self.completed_count,
            "completion": self.completion,
            "command": {
                "forward_mps": self.command.forward_mps,
                "lateral_mps": self.command.lateral_mps,
                "yaw_rate_rps": self.command.yaw_rate_rps,
            },
            "raw_command": {
                "forward_mps": self.raw_command.forward_mps,
                "lateral_mps": self.raw_command.lateral_mps,
                "yaw_rate_rps": self.raw_command.yaw_rate_rps,
            },
            "stop_requested": self.stop_requested,
            "stop_reason": self.stop_reason,
            "safety_latched": self.safety_latched,
            "limited": self.limited,
        }


class SafetySupervisor:
    """Validate commands and latch hard-stop conditions.

    This class does not know how commands reach a robot.  A later real control
    backend must honor ``stop_requested`` and the zero command emitted while a
    stop is latched.
    """

    def __init__(self, config: SafetyConfig | None = None) -> None:
        self.config = config or SafetyConfig()
        self._lock = threading.Lock()
        self._last_perception_time: float | None = None
        self._stop_reason: str | None = None
        self._timeout_reported = False

    @property
    def stop_latched(self) -> bool:
        with self._lock:
            return self._stop_reason is not None

    @property
    def stop_reason(self) -> str | None:
        with self._lock:
            return self._stop_reason

    def reset(self) -> None:
        """Explicitly clear a latched stop for a new supervised session."""

        with self._lock:
            self._stop_reason = None
            self._last_perception_time = None
            self._timeout_reported = False

    def note_perception(self, now: float | None = None) -> None:
        with self._lock:
            self._last_perception_time = time.monotonic() if now is None else now
            self._timeout_reported = False

    def recover_readonly_timeout(self, now: float, *, motion_enabled: bool) -> bool:
        """Only the non-actuating observer may recover a perception timeout."""
        if motion_enabled:
            return False
        with self._lock:
            if not (self._stop_reason or '').startswith('perception_timeout:'):
                return False
            self._stop_reason = None
            self._last_perception_time = now
            self._timeout_reported = False
            return True

    def request_stop(self, reason: str) -> None:
        reason = reason.strip() or "unspecified_stop"
        with self._lock:
            if self._stop_reason is None:
                self._stop_reason = reason

    def poll_timeout(self, now: float | None = None) -> str | None:
        """Latch and return a perception timeout exactly once."""

        timestamp = time.monotonic() if now is None else now
        with self._lock:
            if self._last_perception_time is None or self._timeout_reported:
                return None
            age = timestamp - self._last_perception_time
            if age <= self.config.perception_timeout_s:
                return None
            reason = f"perception_timeout:{age:.3f}s"
            if self._stop_reason is None:
                self._stop_reason = reason
            self._timeout_reported = True
            return reason

    def supervise(self, decision: NavigationDecision) -> SupervisedCommand:
        already_latched = self.stop_latched
        if decision.completion is not None:
            self.request_stop(
                f"navigation_completed:{decision.completion.reason}"
            )

        raw = decision.command
        values = (raw.forward_mps, raw.lateral_mps, raw.yaw_rate_rps)
        invalid = not all(math.isfinite(value) for value in values)
        if invalid:
            self.request_stop("non_finite_navigation_command")

        limited = False
        if invalid:
            safe = VelocityCommand()
        else:
            safe = VelocityCommand(
                forward_mps=self._clip(
                    raw.forward_mps, self.config.max_abs_forward_mps
                ),
                lateral_mps=self._clip(
                    raw.lateral_mps, self.config.max_abs_lateral_mps
                ),
                yaw_rate_rps=self._clip(
                    raw.yaw_rate_rps, self.config.max_abs_yaw_rate_rps
                ),
            )
            limited = safe != raw

        with self._lock:
            reason = self._stop_reason
        if reason is not None:
            safe = VelocityCommand()

        completion = (
            decision.completion.to_dict()
            if decision.completion is not None and not already_latched
            else None
        )
        return SupervisedCommand(
            command=safe,
            raw_command=raw,
            navigation_state=(
                "stopped" if already_latched else decision.state.value
            ),
            active_target_id=(
                None if already_latched else decision.active_target_id
            ),
            active_target_class=(
                None if already_latched else decision.active_target_class
            ),
            completed_count=decision.completed_count,
            completion=completion,
            stop_requested=reason is not None,
            stop_reason=reason,
            safety_latched=reason is not None,
            limited=limited,
        )

    @staticmethod
    def _clip(value: float, limit: float) -> float:
        return max(-limit, min(limit, value))
