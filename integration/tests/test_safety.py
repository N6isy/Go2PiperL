from __future__ import annotations

import math
import unittest

from go2_navigation import (
    CompletionEvent,
    NavigationDecision,
    NavigationState,
    VelocityCommand,
)
from integration.safety import SafetyConfig, SafetySupervisor


def decision(command: VelocityCommand) -> NavigationDecision:
    return NavigationDecision(
        command=command,
        state=NavigationState.APPROACH,
        active_target_id=1,
        active_target_class="bowl",
        completion=None,
        completed_count=0,
    )


class SafetyTests(unittest.TestCase):
    def test_readonly_timeout_recovery_never_clears_motion_or_operator_stop(self):
        supervisor = SafetySupervisor(SafetyConfig(perception_timeout_s=1.0))
        supervisor.note_perception(now=10)
        supervisor.poll_timeout(now=12)
        self.assertFalse(supervisor.recover_readonly_timeout(13, motion_enabled=True))
        self.assertTrue(supervisor.stop_latched)
        self.assertTrue(supervisor.recover_readonly_timeout(13, motion_enabled=False))
        self.assertFalse(supervisor.stop_latched)
        supervisor.request_stop('operator')
        self.assertFalse(supervisor.recover_readonly_timeout(14, motion_enabled=False))
        self.assertEqual(supervisor.stop_reason, 'operator')

    def test_zero_lateral_limit_disables_lateral_motion(self):
        supervisor = SafetySupervisor(
            SafetyConfig(max_abs_lateral_mps=0.0)
        )
        raw_decision = decision(
            VelocityCommand(
                forward_mps=0.1,
                lateral_mps=0.2,
                yaw_rate_rps=0.1,
            )
        )

        supervised = supervisor.supervise(raw_decision)

        self.assertEqual(supervised.command.lateral_mps, 0.0)
        self.assertEqual(supervised.command.forward_mps, 0.1)
        self.assertTrue(supervised.limited)

    def test_valid_command_passes(self) -> None:
        supervisor = SafetySupervisor()
        raw = VelocityCommand(0.2, -0.1, 0.3)
        result = supervisor.supervise(decision(raw))
        self.assertEqual(result.command, raw)
        self.assertFalse(result.stop_requested)

    def test_command_is_limited(self) -> None:
        supervisor = SafetySupervisor(
            SafetyConfig(0.2, 0.1, 0.4, perception_timeout_s=1.0)
        )
        result = supervisor.supervise(
            decision(VelocityCommand(0.8, -0.5, 1.2))
        )
        self.assertEqual(result.command, VelocityCommand(0.2, -0.1, 0.4))
        self.assertTrue(result.limited)
        self.assertFalse(result.stop_requested)

    def test_non_finite_command_latches_stop(self) -> None:
        supervisor = SafetySupervisor()
        result = supervisor.supervise(
            decision(VelocityCommand(math.nan, 0.0, 0.0))
        )
        self.assertEqual(result.command, VelocityCommand())
        self.assertTrue(result.stop_requested)
        self.assertEqual(result.stop_reason, "non_finite_navigation_command")

    def test_perception_timeout_is_reported_once_and_latched(self) -> None:
        supervisor = SafetySupervisor(
            SafetyConfig(perception_timeout_s=1.0)
        )
        supervisor.note_perception(now=10.0)
        self.assertIsNone(supervisor.poll_timeout(now=10.9))
        reason = supervisor.poll_timeout(now=11.1)
        self.assertIsNotNone(reason)
        self.assertIsNone(supervisor.poll_timeout(now=12.0))
        result = supervisor.supervise(decision(VelocityCommand(0.1, 0.0, 0.0)))
        self.assertEqual(result.command, VelocityCommand())
        self.assertTrue(result.stop_requested)

    def test_reset_is_explicit(self) -> None:
        supervisor = SafetySupervisor()
        supervisor.request_stop("operator")
        self.assertTrue(supervisor.stop_latched)
        supervisor.reset()
        self.assertFalse(supervisor.stop_latched)

    def test_completion_latches_stop_until_reset(self) -> None:
        supervisor = SafetySupervisor()
        completed = NavigationDecision(
            command=VelocityCommand(),
            state=NavigationState.COMPLETED,
            active_target_id=None,
            active_target_class=None,
            completion=CompletionEvent(1, "bowl", "distance_reached", 0.45),
            completed_count=1,
        )
        result = supervisor.supervise(completed)
        self.assertTrue(result.stop_requested)
        self.assertEqual(
            result.stop_reason, "navigation_completed:distance_reached"
        )
        next_result = supervisor.supervise(
            decision(VelocityCommand(0.2, 0.0, 0.1))
        )
        self.assertEqual(next_result.command, VelocityCommand())
        self.assertEqual(next_result.navigation_state, "stopped")
        self.assertIsNone(next_result.active_target_id)
        self.assertIsNone(next_result.active_target_class)
        repeated_completion = supervisor.supervise(completed)
        self.assertEqual(repeated_completion.navigation_state, "stopped")
        self.assertIsNone(repeated_completion.completion)


if __name__ == "__main__":
    unittest.main()
