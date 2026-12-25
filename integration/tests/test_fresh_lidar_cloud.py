from __future__ import annotations

import pytest
from builtin_interfaces.msg import Time
from sensor_msgs.msg import PointCloud2, PointField

from collections import deque
from types import SimpleNamespace

from fresh_lidar_cloud import (
    FreshLidarCloud,
    active_cloud_window_size,
    merge_recent_clouds,
    should_freeze_slam_scan,
)


def make_cloud(value: int) -> PointCloud2:
    cloud = PointCloud2()
    cloud.header.frame_id = "odom"
    cloud.height = 1
    cloud.width = 1
    cloud.fields = [PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1)]
    cloud.point_step = 4
    cloud.row_step = 4
    cloud.data = bytes([value, 0, 0, 0])
    return cloud


def test_merges_only_recent_frames_and_uses_host_stamp() -> None:
    stamp = Time(sec=123, nanosec=456)
    result = merge_recent_clouds((make_cloud(1), make_cloud(2)), stamp)
    assert result.header.frame_id == "odom"
    assert result.header.stamp == stamp
    assert result.width == 2
    assert result.row_step == 8
    assert bytes(result.data) == bytes([1, 0, 0, 0, 2, 0, 0, 0])


def test_rejects_bad_layout_instead_of_publishing_malformed_cloud() -> None:
    cloud = make_cloud(1)
    cloud.row_step = 8
    with pytest.raises(ValueError, match="unpad"):
        merge_recent_clouds((cloud,), Time())


def test_rejects_non_odom_source() -> None:
    cloud = make_cloud(1)
    cloud.header.frame_id = "base"
    with pytest.raises(ValueError, match="odom"):
        merge_recent_clouds((cloud,), Time())


def test_resume_after_gap_drops_pre_gap_geometry(monkeypatch) -> None:
    monkeypatch.setattr("fresh_lidar_cloud.time.monotonic", lambda: 20.0)
    old = make_cloud(1)
    old.header.stamp.sec = 10
    node = SimpleNamespace(clouds=deque([old], maxlen=12), last_source_stamp=(10, 0),
                           last_received_at=10.0, received_count=1)
    new = make_cloud(2)
    new.header.stamp.sec = 20
    FreshLidarCloud.on_cloud(node, new)
    assert list(node.clouds) == [new]
    assert node.received_count == 2
    assert node.last_received_at == 20.0


@pytest.mark.parametrize("sec", [9, 10])
def test_repeated_or_older_frame_cannot_refresh_age(monkeypatch, sec) -> None:
    monkeypatch.setattr("fresh_lidar_cloud.time.monotonic", lambda: 20.0)
    node = SimpleNamespace(clouds=deque(maxlen=12), last_source_stamp=(10, 0),
                           last_received_at=10.0, received_count=1)
    cloud = make_cloud(2)
    cloud.header.stamp.sec = sec
    FreshLidarCloud.on_cloud(node, cloud)
    assert not node.clouds
    assert node.last_received_at == 10.0
    assert node.received_count == 1


def test_freeze_slam_during_fast_yaw_rotation_and_resume_when_calm() -> None:
    # 站立转弯时绝不冻结 /scan 且保持 12 帧满窗（防止 pointcloud_to_laserscan 有效格点 <30 静默断流）
    assert should_freeze_slam_scan(sport_mode=3, pitch_deg=0.5, state_age_s=0.1, yaw_speed_rps=0.46) is False
    assert should_freeze_slam_scan(sport_mode=3, pitch_deg=0.5, state_age_s=0.1, yaw_speed_rps=0.22) is False
    assert active_cloud_window_size(0.46, 0.1) == 12
    assert active_cloud_window_size(0.22, 0.1) == 12
    # 静止或慢速直行使用 12 帧完整窗口
    assert should_freeze_slam_scan(sport_mode=1, pitch_deg=0.5, state_age_s=0.1, yaw_speed_rps=0.04) is False
    assert active_cloud_window_size(0.04, 0.1) == 12
    # 趴卧或大俯仰继续冻结
    assert should_freeze_slam_scan(sport_mode=5, pitch_deg=0.0, state_age_s=0.1, yaw_speed_rps=0.0) is True
    assert should_freeze_slam_scan(sport_mode=1, pitch_deg=14.0, state_age_s=0.1, yaw_speed_rps=0.0) is True
