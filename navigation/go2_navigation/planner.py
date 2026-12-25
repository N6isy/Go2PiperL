"""Extension point for obstacle avoidance and map-based local planning."""

from __future__ import annotations

from typing import Protocol

from .models import NavigationFrame, NavigationState, TargetObservation, VelocityCommand


class NavigationPlanner(Protocol):
    """Transform a state-machine command into a safe executable command."""

    def plan(
        self,
        *,
        frame: NavigationFrame,
        target: TargetObservation | None,
        state: NavigationState,
        desired_command: VelocityCommand,
    ) -> VelocityCommand: ...


class PassthroughPlanner:
    """Default planner used until obstacle avoidance is installed."""

    def plan(
        self,
        *,
        frame: NavigationFrame,
        target: TargetObservation | None,
        state: NavigationState,
        desired_command: VelocityCommand,
    ) -> VelocityCommand:
        return desired_command

