from __future__ import annotations

import json
import unittest
from pathlib import Path
from unittest.mock import patch

from integration.arm_pick_handoff import (
    arm_pick_seed,
    body_point_to_odom,
    dynamic_lateral_pick_seed,
    odom_point_to_body,
    pick_result_error,
    stowed_maximum_delta,
)
from integration.sinks import UdpCommandSink
from integration.return_maneuver_policy import (
    choose_start_maneuver,
    usable_scan_range,
)


class ReturnManeuverPolicyTests(unittest.TestCase):
    def test_scan_infinity_means_clear_only_for_positive_infinity(self) -> None:
        self.assertEqual(usable_scan_range(float("inf"), 0.35, 5.0), 5.0)
        self.assertIsNone(usable_scan_range(float("-inf"), 0.35, 5.0))
        self.assertIsNone(usable_scan_range(float("nan"), 0.35, 5.0))
        self.assertEqual(usable_scan_range(0.80, 0.35, 5.0), 0.80)
        self.assertIsNone(usable_scan_range(0.20, 0.35, 5.0))

    def test_clear_front_needs_no_escape(self) -> None:
        self.assertEqual(
            choose_start_maneuver(
                {"front": 0.80, "left": 0.20, "right": 0.20, "rear": 0.20},
                0.0,
            ),
            "none",
        )

    def test_clear_front_delegates_large_heading_to_smac_hybrid(self) -> None:
        clear = {"front": 1.20, "left": 1.10, "right": 1.10, "rear": 1.20}
        self.assertEqual(choose_start_maneuver(clear, 2.90), "none")
        self.assertEqual(choose_start_maneuver(clear, -2.90), "none")

    def test_front_blocked_uses_only_checked_backup_or_stop(self) -> None:
        self.assertEqual(
            choose_start_maneuver(
                {"front": 0.40, "left": 1.20, "right": 1.20, "rear": 1.00},
                -0.5,
            ),
            "backup",
        )
        self.assertEqual(
            choose_start_maneuver(
                {"front": 0.40, "left": 0.30, "right": 0.30, "rear": 0.50},
                -0.5,
            ),
            "stop",
        )

    def test_invalid_clearance_is_fail_closed(self) -> None:
        self.assertEqual(choose_start_maneuver({}, 0.0), "stop")
        self.assertEqual(
            choose_start_maneuver(
                {"front": 1.0, "left": 1.0, "right": 1.0, "rear": 1.0},
                None,
            ),
            "stop",
        )
        self.assertEqual(
            choose_start_maneuver(
                {
                    "front": float("nan"),
                    "left": 1.0,
                    "right": 1.0,
                    "rear": 1.0,
                },
                0.0,
            ),
            "stop",
        )


class UdpCommandSinkTests(unittest.TestCase):
    def test_gateway_reset_epoch_is_consumed_once(self) -> None:
        class FakeSocket:
            def __init__(self) -> None:
                self.sent = []
                self.received = []

            def setblocking(self, value) -> None:
                del value

            def sendto(self, data, peer) -> None:
                self.sent.append((data, peer))

            def recvfrom(self, size):
                del size
                if not self.received:
                    raise BlockingIOError
                return self.received.pop(0)

            def close(self) -> None:
                pass

        fake = FakeSocket()
        record = {
            "frame_index": 17,
            "camera_timestamp_ms": 1234.5,
            "navigation_state": "search",
            "active_target_id": None,
            "active_target_class": None,
            "command": {},
            "stop_requested": False,
        }
        with patch("integration.sinks.socket.socket", return_value=fake):
            sink = UdpCommandSink("127.0.0.1", 5602)
            sink.send(record)
            data, peer = fake.sent[-1]
            self.assertEqual(json.loads(data)["frame_index"], 17)
            self.assertEqual(json.loads(data)["camera_timestamp_ms"], 1234.5)
            sequence = json.loads(data.decode("utf-8"))["sequence"]
            fake.received.append(
                (
                    json.dumps(
                        {
                            "version": 1,
                            "gateway": "ok",
                            "sequence": sequence,
                            "latched_reason": None,
                            "reset_epoch": 1,
                        }
                    ).encode("utf-8"),
                    peer,
                )
            )
            sink.send(record)
            self.assertTrue(sink.consume_reset_requested())
            self.assertFalse(sink.consume_reset_requested())
            sink.close()


class AutomaticArmPickTests(unittest.TestCase):
    def test_visual_target_round_trip_and_checked_dynamic_lateral_seed(self) -> None:
        odom = body_point_to_odom(
            (0.40, -0.05, 0.02),
            robot_x_m=1.0,
            robot_y_m=2.0,
            robot_yaw_rad=0.5,
        )
        body = odom_point_to_body(
            odom,
            robot_x_m=1.0,
            robot_y_m=2.0,
            robot_yaw_rad=0.5,
        )
        for actual, expected in zip(body, (0.40, -0.05, 0.02)):
            self.assertAlmostEqual(actual, expected)

        seed, source = dynamic_lateral_pick_seed(
            "right",
            (0.04, -0.37, 0.0),
            fallback_forward_m=0.0,
            fallback_lateral_m=0.35,
            height_m=-0.20,
        )
        self.assertEqual(seed, (0.0, -0.37, -0.20))
        self.assertEqual(source, "front_rgbd_odom_lateral")

        seed, source = dynamic_lateral_pick_seed(
            "right",
            (0.04, 0.37, 0.0),
            fallback_forward_m=0.0,
            fallback_lateral_m=0.35,
            height_m=-0.20,
        )
        self.assertEqual(seed, (0.0, -0.35, -0.20))
        self.assertIn("target_side_mismatch", source)

    def test_target_side_maps_to_d1_y_and_rejects_invalid_input(self) -> None:
        self.assertEqual(
            arm_pick_seed("left", forward_m=0.0, lateral_m=0.35, height_m=-0.20),
            (0.0, 0.35, -0.20),
        )
        self.assertEqual(
            arm_pick_seed("right", forward_m=0.0, lateral_m=0.35, height_m=-0.20),
            (0.0, -0.35, -0.20),
        )
        with self.assertRaises(ValueError):
            arm_pick_seed("unknown", forward_m=0.0, lateral_m=0.35, height_m=-0.20)
        with self.assertRaises(ValueError):
            arm_pick_seed("left", forward_m=0.0, lateral_m=-0.35, height_m=-0.20)

    def test_only_complete_carry_result_is_accepted(self) -> None:
        base = dict(
            action_status=4,
            action_succeeded_status=4,
            success=True,
            final_task_state=2,
            ready_carry_state=2,
            payload_state=1,
            payload_held_state=1,
        )
        self.assertIsNone(pick_result_error(**base))
        for change in (
            {"action_status": 6},
            {"success": False},
            {"final_task_state": 1},
            {"payload_state": 0},
        ):
            values = dict(base)
            values.update(change)
            self.assertIsNotNone(pick_result_error(**values))

    def test_live_launcher_enables_one_full_pick_goal(self) -> None:
        root = Path(__file__).resolve().parents[1]
        launcher = (root / "run_go2_task_gateway.sh").read_text(encoding="utf-8")
        gateway = (root / "go2_sport_task_gateway.py").read_text(encoding="utf-8")
        self.assertIn("--auto-arm-pick", launcher)
        self.assertIn('ARM_PICK_TRANSPORT="subprocess-fastrtps"', launcher)
        self.assertIn("--resume-lying-arm-pick", launcher)
        self.assertIn('ARM_PICK_ACTION="/arm/tasks/pick_object"', launcher)
        self.assertIn('ARM_PICK_LATERAL_M="0.35"', launcher)
        self.assertIn('ARM_PICK_HEIGHT_M="-0.20"', launcher)
        self.assertIn('ARM_TASK_STATUS_DISCOVERY_TIMEOUT="10.0"', launcher)
        self.assertIn('POST_CENTER_TURN_DEGREES="97.0"', launcher)
        self.assertIn('POST_TURN_LATERAL_DISTANCE="0.18"', launcher)
        self.assertIn('ARM_JOINT_TOPIC="/d1/joint_states"', launcher)
        self.assertIn('ARM_LEGACY_JOINT_TOPIC="/joint_states"', launcher)
        self.assertIn("--arm-legacy-joint-topic", launcher)
        self.assertIn("--commissioning-skip-arm-pick", launcher)
        self.assertIn('POST_CENTER_TURN_TIMEOUT="25.0"', launcher)
        self.assertIn('POST_CENTER_TURN_MIN_YAW_RATE="0.12"', launcher)
        self.assertIn('POST_LATERAL_FORWARD_DISTANCE="0.10"', launcher)
        self.assertIn('POST_LATERAL_FORWARD_SPEED="0.05"', launcher)
        self.assertIn("PickObject.Goal.GRASP_AND_CARRY", gateway)
        self.assertIn("self.arm_pick_goal_requested = True", gateway)
        self.assertIn("or self.arm_pick_action_succeeded", gateway)
        self.assertIn("self._physical_stowed_error(now)", gateway)
        self.assertIn("self.args.arm_task_status_discovery_timeout", gateway)
        self.assertIn("latest_arm_joint_source", gateway)
        self.assertIn("messages without Joint0..Joint5", gateway)

    def test_physical_stowed_delta_is_checked(self) -> None:
        self.assertAlmostEqual(
            stowed_maximum_delta([0.0, -1.54, 1.55, 0.0, 0.01, 0.0]),
            0.01,
        )
        self.assertGreater(
            stowed_maximum_delta([0.0, -1.54, 1.55, 0.0, 0.40, 0.0]),
            0.034906585,
        )
        with self.assertRaises(ValueError):
            stowed_maximum_delta([0.0, -1.54])

    def test_commissioning_return_keeps_fake_payload_out_of_d1(self) -> None:
        root = Path(__file__).resolve().parents[1]
        supervisor = (root / "run_integrated_real_task.sh").read_text(
            encoding="utf-8"
        )
        gateway = (root / "go2_sport_task_gateway.py").read_text(encoding="utf-8")
        return_client = (root / "return_payload_to_drop_zone.py").read_text(
            encoding="utf-8"
        )
        self.assertIn("--commissioning-return-no-payload", supervisor)
        self.assertIn("--commissioning-return-only", supervisor)
        self.assertIn("--commissioning-skip-arm-pick", supervisor)
        self.assertIn("--commissioning-no-payload", supervisor)
        self.assertIn("--goal patrol-entry", supervisor)
        self.assertIn("/exploration/start", supervisor)
        self.assertIn("if self.args.commissioning_skip_arm_pick:", gateway)
        self.assertIn("skipping D1 pick and standing Go2 up", gateway)
        self.assertIn("[COMMISSIONING NO-PAYLOAD]", gateway)
        self.assertIn("self.path_client.server_is_ready()", return_client)
        self.assertIn("self.navigate_client.server_is_ready()", return_client)
        self.assertIn("execute_navigation", return_client)
        self.assertIn("computed Smac path leaves the transport boundary", return_client)
        self.assertIn("ComputePathToPose", return_client)
        self.assertIn("NavigateToPose", return_client)
        self.assertIn("self.navigate_client.send_goal_async(navigate_goal)", return_client)
        self.assertIn("nav2_lifecycle_active", return_client)
        self.assertIn("State.PRIMARY_STATE_ACTIVE", return_client)
        self.assertIn("velocity_smoother", return_client)
        self.assertIn("settle_navigation_stack", return_client)
        self.assertIn("adaptive_start_maneuver", return_client)
        self.assertIn("BackUp", return_client)
        self.assertNotIn("Spin", return_client)
        self.assertNotIn("--adaptive-start-maneuver", supervisor)
        self.assertIn('self.localization_fresh()', return_client)
        self.assertNotIn(
            "ArmTaskStatus.PAYLOAD_HELD)",
            return_client.split("if args.commissioning_no_payload:", 1)[-1],
        )

    def test_return_planner_uses_full_room_map_with_separate_boundaries(self) -> None:
        root = Path(__file__).resolve().parents[1]
        launch = (root / "return_to_drop_navigation.launch.py").read_text(
            encoding="utf-8"
        )
        planner = (root / "config" / "drop_return_planner.yaml").read_text(
            encoding="utf-8"
        )
        controller = (root / "config" / "drop_return_controller.yaml").read_text(
            encoding="utf-8"
        )
        pause_guard = (root / "return_navigation_pause_guard.py").read_text(
            encoding="utf-8"
        )
        bt_xml = (root / "config" / "navigate_quadruped_return.xml").read_text(
            encoding="utf-8"
        )
        self.assertIn('planner_config_file = integration_dir / "config" / "drop_return_planner.yaml"', launch)
        self.assertIn('bt_xml_file = integration_dir / "config" / "navigate_quadruped_return.xml"', launch)
        self.assertIn('<DistanceController distance="0.50" global_frame="map" robot_base_frame="base">', bt_xml)
        self.assertNotIn('<RateController hz="1.0">', bt_xml)
        self.assertIn('parameters=[str(config_file), pickup_boundary_override]', launch)
        self.assertNotIn('executable="task_navigation_gateway"', launch)
        self.assertIn('map_topic: /map', planner)
        self.assertNotIn('map_topic: /exploration_map', planner)
        self.assertIn('plugin: nav2_navfn_planner/NavfnPlanner', planner)
        self.assertIn('use_astar: true', planner)
        self.assertIn('use_rotate_to_heading: false', controller)
        self.assertIn('allow_reversing: false', controller)
        self.assertNotIn('arc_goal_checker', controller)
        self.assertIn('nav2_controller::PoseProgressChecker', controller)
        self.assertIn('required_movement_radius: 0.18', controller)
        self.assertIn('required_movement_angle: 0.10', controller)
        self.assertIn('movement_time_allowance: 18.0', controller)
        self.assertIn('rotate_to_heading_angular_vel: 0.22', controller)
        self.assertIn('controller_frequency: 10.0', controller)
        self.assertIn('transform_tolerance: 0.50', controller)
        self.assertIn('inflation_radius: 0.30', controller)
        self.assertIn('inflation_radius: 0.30', planner)
        self.assertIn('return_navigation_pause_guard.py', launch)
        self.assertIn('return_motion_diagnostics.py', launch)
        self.assertIn('/return_navigation/confirm_explorer_idle', pause_guard)
        self.assertNotIn('STOP_MOVE_API_ID', pause_guard)

    def test_return_flow_does_not_leave_freeavoid_enabled(self) -> None:
        root = Path(__file__).resolve().parents[1]
        config = (root / "config" / "drop_return_navigation.yaml").read_text(
            encoding="utf-8"
        )
        supervisor = (root / "run_integrated_real_task.sh").read_text(
            encoding="utf-8"
        )
        restorer = (root / "restore_go2_manual_control.py").read_text(
            encoding="utf-8"
        )
        self.assertIn("request_avoidance_on_start: false", config)
        self.assertIn("--restore-manual-control", supervisor)
        self.assertIn("restore_manual_control_mode", supervisor)
        self.assertIn("FREE_AVOID_API_ID = 2048", restorer)
        self.assertIn('default=20.0', restorer)
        self.assertIn('{"data": False}', restorer)
        self.assertNotIn("MOVE_API_ID", restorer)
        self.assertNotIn("STOPMOVE_API_ID", restorer)


if __name__ == "__main__":
    unittest.main()
