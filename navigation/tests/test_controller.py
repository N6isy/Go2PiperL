from __future__ import annotations

import unittest

from go2_navigation import (
    GarbageNavigationController,
    NavigationConfig,
    NavigationFrame,
    NavigationState,
    TargetObservation,
    VelocityCommand,
)


def target(
    source_id: str = "1",
    class_name: str = "bowl",
    *,
    bearing_deg: float = 0.0,
    distance_m: float | None = 1.0,
    status: str = "depth_verified",
    mask_pixels: int = 100,
    bbox_xyxy: tuple[int, int, int, int] | None = (10, 10, 40, 40),
    image_size: tuple[int, int] | None = (100, 100),
) -> TargetObservation:
    return TargetObservation(
        source_id=source_id,
        class_name=class_name,
        confidence=0.9,
        bearing_deg=bearing_deg,
        distance_m=distance_m,
        status=status,
        mask_pixels=mask_pixels,
        bbox_xyxy=bbox_xyxy,
        image_size=image_size,
    )


class ControllerTests(unittest.TestCase):
    def test_no_target_searches(self) -> None:
        decision = GarbageNavigationController().update(NavigationFrame(targets=()))
        self.assertEqual(decision.state, NavigationState.SEARCH)
        self.assertEqual(decision.command.forward_mps, 0.0)
        self.assertGreater(decision.command.yaw_rate_rps, 0.0)

    def test_large_bearing_aligns_before_driving(self) -> None:
        controller = GarbageNavigationController()
        right = controller.update(
            NavigationFrame(targets=(target(bearing_deg=30.0),))
        )
        self.assertEqual(right.state, NavigationState.ALIGN)
        self.assertEqual(right.command.forward_mps, 0.0)
        self.assertLess(right.command.yaw_rate_rps, 0.0)

        controller.reset()
        left = controller.update(
            NavigationFrame(targets=(target(bearing_deg=-30.0),))
        )
        self.assertGreater(left.command.yaw_rate_rps, 0.0)

    def test_centered_target_approaches_with_bounded_speed(self) -> None:
        config = NavigationConfig(max_forward_speed_mps=0.2)
        decision = GarbageNavigationController(config).update(
            NavigationFrame(targets=(target(distance_m=2.0),))
        )
        self.assertEqual(decision.state, NavigationState.APPROACH)
        self.assertEqual(decision.command.forward_mps, 0.2)

    def test_rgb_only_target_uses_rgb_approach(self) -> None:
        decision = GarbageNavigationController().update(
            NavigationFrame(
                targets=(
                    target(distance_m=None, status="rgb_only_far", bearing_deg=4.0),
                )
            )
        )
        self.assertEqual(decision.state, NavigationState.APPROACH_RGB_ONLY)
        self.assertGreater(decision.command.forward_mps, 0.0)

    def test_depth_mode_does_not_complete_on_transient_rgb_only_near(self) -> None:
        controller = GarbageNavigationController(
            NavigationConfig(
                allow_rgb_only_completion=False,
                rgb_only_forward_speed_mps=0.0,
            )
        )
        frame = NavigationFrame(
            targets=(target(distance_m=None, status="rgb_only_near"),)
        )
        first = controller.update(frame)
        second = controller.update(frame)
        self.assertEqual(first.state, NavigationState.APPROACH_RGB_ONLY)
        self.assertEqual(second.state, NavigationState.APPROACH_RGB_ONLY)
        self.assertIsNone(second.completion)
        self.assertEqual(second.command, VelocityCommand())

    def test_nearest_target_is_selected_and_remains_locked(self) -> None:
        controller = GarbageNavigationController()
        first = controller.update(
            NavigationFrame(
                targets=(
                    target("far", "bowl", distance_m=1.5),
                    target("near", "yellow_cube", distance_m=0.8),
                )
            )
        )
        self.assertEqual(first.active_target_class, "yellow_cube")
        second = controller.update(
            NavigationFrame(
                targets=(
                    target("closer", "bowl", distance_m=0.6),
                    target("same", "yellow_cube", distance_m=0.75),
                )
            )
        )
        self.assertEqual(second.active_target_class, "yellow_cube")

    def test_completion_is_confirmed_and_emitted_once(self) -> None:
        controller = GarbageNavigationController()
        frame = NavigationFrame(targets=(target(distance_m=0.39),))
        first = controller.update(frame)
        second = controller.update(frame)
        self.assertIsNone(first.completion)
        self.assertEqual(second.state, NavigationState.COMPLETED)
        self.assertIsNotNone(second.completion)
        self.assertEqual(second.completed_count, 1)
        third = controller.update(NavigationFrame(targets=()))
        self.assertIsNone(third.completion)
        self.assertEqual(third.completed_count, 1)

    def test_continuous_follow_holds_near_and_resumes_when_target_moves(self) -> None:
        controller = GarbageNavigationController(
            NavigationConfig(continuous_follow=True)
        )
        near = target(distance_m=0.37)
        noisy_near = target(distance_m=0.44)
        far = target(distance_m=0.80)

        first = controller.update(NavigationFrame(targets=(near,)))
        held = controller.update(NavigationFrame(targets=(near,)))
        still_held = controller.update(NavigationFrame(targets=(noisy_near,)))
        resumed = controller.update(NavigationFrame(targets=(far,)))

        self.assertIsNone(first.completion)
        self.assertIsNone(held.completion)
        self.assertEqual(held.state, NavigationState.APPROACH)
        self.assertEqual(first.command, VelocityCommand())
        self.assertEqual(held.command, VelocityCommand())
        self.assertEqual(still_held.command, VelocityCommand())
        self.assertGreater(resumed.command.forward_mps, 0.0)

    def test_continuous_follow_centers_close_off_axis_target_without_translation(self) -> None:
        controller = GarbageNavigationController(
            NavigationConfig(continuous_follow=True)
        )
        off_axis = target(distance_m=0.37, bearing_deg=-22.7)
        centered = target(distance_m=0.37, bearing_deg=3.0)

        turning = controller.update(NavigationFrame(targets=(off_axis,)))
        controller.update(NavigationFrame(targets=(off_axis,)))
        held = controller.update(NavigationFrame(targets=(centered,)))

        self.assertEqual(turning.state, NavigationState.ALIGN)
        self.assertEqual(turning.command.forward_mps, 0.0)
        self.assertEqual(turning.command.lateral_mps, 0.0)
        self.assertGreater(turning.command.yaw_rate_rps, 0.0)
        self.assertEqual(held.state, NavigationState.APPROACH)
        self.assertEqual(held.command, VelocityCommand())

    def test_continuous_follow_locks_centered_distance_reached_target_when_lost(self) -> None:
        controller = GarbageNavigationController(
            NavigationConfig(continuous_follow=True, max_missed_frames=2)
        )

        near = target(
            "old",
            "bowl",
            distance_m=0.37,
            bearing_deg=0.0,
            bbox_xyxy=(10, 10, 40, 99),
            image_size=(100, 100),
        )

        first = controller.update(NavigationFrame(targets=(near,)))
        held = controller.update(NavigationFrame(targets=(near,)))
        locked_id = held.active_target_id

        self.assertEqual(first.command, VelocityCommand())
        self.assertEqual(held.command, VelocityCommand())
        self.assertEqual(held.state, NavigationState.APPROACH)
        self.assertIsNotNone(locked_id)

        first_miss = controller.update(NavigationFrame(targets=()))
        second_miss = controller.update(NavigationFrame(targets=()))

        replacement = target(
            "new",
            "yellow_cube",
            distance_m=0.80,
            bearing_deg=0.0,
        )
        after_budget = controller.update(
            NavigationFrame(targets=(replacement,))
        )

        for decision in (first_miss, second_miss, after_budget):
            self.assertEqual(decision.state, NavigationState.APPROACH)
            self.assertEqual(decision.command, VelocityCommand())
            self.assertEqual(decision.active_target_id, locked_id)
            self.assertEqual(decision.active_target_class, "bowl")

    def test_continuous_follow_locks_centered_bottom_edge_target_when_lost(self) -> None:
        controller = GarbageNavigationController(
            NavigationConfig(continuous_follow=True, max_missed_frames=2)
        )

        near_bottom = target(
            "old",
            "bowl",
            distance_m=0.44,
            bearing_deg=0.0,
            bbox_xyxy=(10, 10, 40, 99),
            image_size=(100, 100),
        )

        acquired = controller.update(
            NavigationFrame(targets=(near_bottom,))
        )
        locked_id = acquired.active_target_id

        first_miss = controller.update(NavigationFrame(targets=()))
        second_miss = controller.update(NavigationFrame(targets=()))

        replacement = target(
            "new",
            "yellow_cube",
            distance_m=0.80,
            bearing_deg=0.0,
        )
        after_budget = controller.update(
            NavigationFrame(targets=(replacement,))
        )

        self.assertIsNotNone(locked_id)

        for decision in (first_miss, second_miss, after_budget):
            self.assertEqual(decision.state, NavigationState.APPROACH)
            self.assertEqual(decision.command, VelocityCommand())
            self.assertEqual(decision.active_target_id, locked_id)
            self.assertEqual(decision.active_target_class, "bowl")

    def test_continuous_follow_releases_lost_near_target_and_selects_another(self) -> None:
        controller = GarbageNavigationController(
            NavigationConfig(continuous_follow=True, max_missed_frames=2)
        )
        controller.update(
            NavigationFrame(targets=(target("old", "bowl", distance_m=0.37),))
        )

        first_miss = controller.update(NavigationFrame(targets=()))
        second_miss = controller.update(NavigationFrame(targets=()))
        replacement = target("new", "yellow_cube", distance_m=0.85)
        switched = controller.update(NavigationFrame(targets=(replacement,)))

        self.assertEqual(first_miss.state, NavigationState.REACQUIRE)
        self.assertEqual(first_miss.command, VelocityCommand())
        self.assertEqual(second_miss.state, NavigationState.REACQUIRE)
        self.assertEqual(switched.active_target_class, "yellow_cube")
        self.assertEqual(switched.state, NavigationState.APPROACH)
        self.assertGreater(switched.command.forward_mps, 0.0)

    def test_missing_target_reacquires_then_returns_to_search(self) -> None:
        config = NavigationConfig(max_missed_frames=2)
        controller = GarbageNavigationController(config)
        controller.update(
            NavigationFrame(targets=(target(bearing_deg=5.0, distance_m=1.0),))
        )
        first_miss = controller.update(NavigationFrame(targets=()))
        second_miss = controller.update(NavigationFrame(targets=()))
        final_miss = controller.update(NavigationFrame(targets=()))
        self.assertEqual(first_miss.state, NavigationState.REACQUIRE)
        self.assertEqual(second_miss.state, NavigationState.REACQUIRE)
        self.assertEqual(final_miss.state, NavigationState.SEARCH)

    def test_injected_planner_can_override_command(self) -> None:
        class StopPlanner:
            def plan(self, **kwargs) -> VelocityCommand:
                del kwargs
                return VelocityCommand()

        decision = GarbageNavigationController(planner=StopPlanner()).update(
            NavigationFrame(targets=(target(distance_m=2.0),))
        )
        self.assertEqual(decision.command, VelocityCommand())


if __name__ == "__main__":
    unittest.main()
