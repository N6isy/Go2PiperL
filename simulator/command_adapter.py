"""Validated high-level velocity latch for simulator integration tests."""

from __future__ import annotations

import math
from collections.abc import Sequence


class VelocityCommandLatch:
    """Hold the newest ``[vx, vy, wz]`` command and fail closed on bad input."""

    def __init__(self, timeout_s: float):
        if not math.isfinite(timeout_s) or timeout_s <= 0.0:
            raise ValueError("timeout_s must be finite and positive")
        self.timeout_s = float(timeout_s)
        self.reset()

    @property
    def stop_reason(self) -> str | None:
        return self._stop_reason

    def reset(self) -> None:
        self._command = (0.0, 0.0, 0.0)
        self._last_update_s: float | None = None
        self._stop_reason: str | None = None

    def update(self, command: Sequence[float], now_s: float) -> None:
        if self._stop_reason is not None:
            return
        if not math.isfinite(now_s):
            self._latch("non_finite_command_time")
            return
        try:
            values = tuple(float(value) for value in command)
        except (TypeError, ValueError):
            self._latch("invalid_velocity_command")
            return
        if len(values) != 3:
            self._latch(f"invalid_velocity_command_length:{len(values)}")
            return
        if not all(math.isfinite(value) for value in values):
            self._latch("non_finite_velocity_command")
            return
        self._command = values
        self._last_update_s = float(now_s)

    def sample(self, now_s: float) -> tuple[float, float, float]:
        if self._stop_reason is not None:
            return (0.0, 0.0, 0.0)
        if self._last_update_s is None:
            return (0.0, 0.0, 0.0)
        age = float(now_s) - self._last_update_s
        if not math.isfinite(age) or age < 0.0:
            self._latch("invalid_command_age")
        elif age > self.timeout_s:
            self._latch(f"velocity_command_timeout:{age:.3f}s")
        return (0.0, 0.0, 0.0) if self._stop_reason else self._command

    def _latch(self, reason: str) -> None:
        self._command = (0.0, 0.0, 0.0)
        self._stop_reason = reason
