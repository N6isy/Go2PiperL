from __future__ import annotations

from types import SimpleNamespace
import time
import math

import pytest
from rclpy.time import Time
from d1_interfaces.msg import ArmTaskStatus

from return_payload_to_drop_zone import PayloadReturnClient, load_goal_pose, arrival_error


def test_arrival_checks_actual_target_not_only_action_result():
    assert arrival_error(None, (-1.7, 0.3, -90)) == (math.inf, math.inf)
    distance, heading = arrival_error((-0.7, 0.3, -math.pi / 2), (-1.7, 0.3, -90))
    assert distance == pytest.approx(1.0)
    assert heading == pytest.approx(0)


def test_arrival_wraps_heading_and_rejects_nan():
    assert arrival_error((0, 0, math.radians(179)), (0, 0, -179))[1] == pytest.approx(math.radians(2))
    assert arrival_error((math.nan, 0, 0), (0, 0, 0)) == (math.inf, math.inf)


class FakeBuffer:
    def __init__(self, stamp_ns: int) -> None:
        self.stamp_ns = stamp_ns

    def lookup_transform(self, parent, child, when, timeout):
        return SimpleNamespace(
            header=SimpleNamespace(stamp=Time(nanoseconds=self.stamp_ns).to_msg())
        )


def fake_client(now_ns: int, stamp_ns: int):
    return SimpleNamespace(
        get_clock=lambda: SimpleNamespace(now=lambda: Time(nanoseconds=now_ns)),
        tf_buffer=FakeBuffer(stamp_ns),
    )


def test_recent_map_and_odom_transforms_are_accepted() -> None:
    client = fake_client(10_000_000_000, 9_500_000_000)
    assert PayloadReturnClient.localization_fresh(client)


def test_cached_map_transform_is_not_live_localization() -> None:
    client = fake_client(10_000_000_000, 6_000_000_000)
    assert not PayloadReturnClient.localization_fresh(client)


def test_future_dated_transform_is_rejected() -> None:
    client = fake_client(10_000_000_000, 11_000_000_000)
    assert not PayloadReturnClient.localization_fresh(client)


def test_single_fresh_scan_required() -> None:
    client = SimpleNamespace(
        count_publishers=lambda topic: 1,
        scan_received_at=time.monotonic() - 0.2,
    )
    assert PayloadReturnClient.scan_fresh(client)
    client.scan_received_at = time.monotonic() - 3.0
    assert not PayloadReturnClient.scan_fresh(client)
    client.scan_received_at = time.monotonic()
    client.count_publishers = lambda topic: 2
    assert not PayloadReturnClient.scan_fresh(client)


def test_pending_drop_candidate_requires_explicit_commissioning(tmp_path) -> None:
    config = tmp_path / "mission.yaml"
    config.write_text(
        "drop_zone:\n  staging_pose:\n    frame_id: map\n    x_m: -1.7\n    y_m: 0.3\n"
        "    yaw_deg: -90.0\n    validation: front_approach_candidate_pending_nav_verification\n",
        encoding="utf-8",
    )
    with pytest.raises(ValueError, match="required validation"):
        load_goal_pose(config, "drop")
    assert load_goal_pose(config, "drop", True) == (-1.7, 0.3, -90.0)


def test_other_unverified_drop_cannot_be_commissioned(tmp_path) -> None:
    config = tmp_path / "mission.yaml"
    config.write_text(
        "drop_zone:\n  staging_pose:\n    frame_id: map\n    x_m: -1.7\n    y_m: 0.3\n"
        "    yaw_deg: -90.0\n    validation: unknown\n",
        encoding="utf-8",
    )
    with pytest.raises(ValueError, match="required validation"):
        load_goal_pose(config, "drop", True)


def test_post_drop_patrol_entry_requires_empty_stowed_d1() -> None:
    client = SimpleNamespace(
        arm_status=SimpleNamespace(
            state=ArmTaskStatus.READY_STOWED,
            payload_state=ArmTaskStatus.PAYLOAD_EMPTY,
            canonical_pose=ArmTaskStatus.POSE_STOWED,
        )
    )
    assert PayloadReturnClient.empty_ready(client)
    client.arm_status.payload_state = ArmTaskStatus.PAYLOAD_HELD
    assert not PayloadReturnClient.empty_ready(client)
