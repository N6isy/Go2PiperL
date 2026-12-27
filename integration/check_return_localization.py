#!/usr/bin/env python3
"""Check the already-running room localization before any return task starts."""
import math
import time
import argparse
from pathlib import Path
import yaml

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import PoseWithCovarianceStamped
from std_msgs.msg import Bool
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from tf2_ros import Buffer, TransformListener


def near_fixed_start(pose, expected):
    heading_error = math.atan2(math.sin(math.radians(pose[2]-expected[2])),
                               math.cos(math.radians(pose[2]-expected[2])))
    return (all(math.isfinite(v) for v in (*pose, *expected))
            and math.hypot(pose[0]-expected[0], pose[1]-expected[1]) <= 0.35
            and abs(heading_error) <= math.radians(10))


class StableReadiness:
    """Require continuously fresh data, never reset DDS just to poll readiness."""
    def __init__(self, duration):
        self.duration = duration
        self.since = None

    def observe(self, ready, now):
        if not ready:
            self.since = None
            return False
        if self.since is None:
            self.since = now
        return now-self.since >= self.duration


class Check(Node):
    def __init__(self):
        super().__init__("check_return_localization")
        self.scan_at = 0.0
        self.match_at = 0.0
        self.initial_pose_seen = False
        self.create_subscription(LaserScan, "/scan", self._scan, qos_profile_sensor_data)
        self.create_subscription(PoseWithCovarianceStamped, "/pose", self._match, 10)
        marker_qos = QoSProfile(depth=1)
        marker_qos.reliability = ReliabilityPolicy.RELIABLE
        marker_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self.create_subscription(Bool, "/basket_localization/initial_pose_seen",
                                 self._marker, marker_qos)
        self.buffer = Buffer(cache_time=Duration(seconds=5.0))
        self.listener = TransformListener(self.buffer, self)

    def _scan(self, _message):
        self.scan_at = time.monotonic()

    def _marker(self, message):
        self.initial_pose_seen = bool(message.data)

    def _match(self, message):
        age = (self.get_clock().now().nanoseconds -
               Time.from_msg(message.header.stamp).nanoseconds) / 1e9
        if message.header.frame_id == "map" and -0.5 <= age <= 1.5:
            self.match_at = time.monotonic()

    def result(self):
        if (not self.initial_pose_seen or self.count_publishers("/scan") != 1
                or self.count_publishers("/pose") != 1
                or time.monotonic() - self.scan_at > 1.5
                or time.monotonic() - self.match_at > 1.5):
            return None
        now = self.get_clock().now().nanoseconds
        for parent, child in (("map", "odom"), ("odom", "base")):
            try:
                value = self.buffer.lookup_transform(parent, child, Time(),
                                                     timeout=Duration(seconds=0.1))
            except Exception:
                return None
            age = (now - Time.from_msg(value.header.stamp).nanoseconds) / 1e9
            if age < -0.5 or age > 2.0:
                return None
        try:
            pose = self.buffer.lookup_transform("map", "base", Time(),
                                                timeout=Duration(seconds=0.1))
        except Exception:
            return None
        x, y = pose.transform.translation.x, pose.transform.translation.y
        q = pose.transform.rotation
        yaw_deg = math.degrees(math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        ))
        if not all(math.isfinite(v) for v in (x, y, yaw_deg)):
            return None
        return x, y, yaw_deg

    def diagnose_cn(self) -> str:
        """返回定位门禁未通过的具体中文分项原因与操作指引。"""
        now_m = time.monotonic()
        scan_pubs = self.count_publishers("/scan")
        pose_pubs = self.count_publishers("/pose")
        scan_fresh = self.scan_at > 0.0 and (now_m - self.scan_at) <= 1.5
        match_fresh = self.match_at > 0.0 and (now_m - self.match_at) <= 1.5

        raw_xyyaw = ""
        try:
            tr = self.buffer.lookup_transform("map", "base", Time(), timeout=Duration(seconds=0.05))
            q = tr.transform.rotation
            yd = math.degrees(math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)))
            raw_xyyaw = f"（当前 SLAM 粗估位姿: x={tr.transform.translation.x:+.2f}m, y={tr.transform.translation.y:+.2f}m, yaw={yd:+.1f}°）"
        except Exception:
            raw_xyyaw = ""

        reasons: list[str] = []
        if scan_pubs != 1 or not scan_fresh:
            reasons.append(f"/scan 激光未实时刷新 (发布者={scan_pubs}, fresh={scan_fresh}) —— 请确认 Go2 已起立进入 RL_ACTIVE 且 T2 雷达中继在线")
        if pose_pubs != 1 or not match_fresh:
            reasons.append(f"/pose SLAM 匹配未实时刷新 (发布者={pose_pubs}, fresh={match_fresh}) —— 请检查 T4 定位栈是否正常运行")
        if not self.initial_pose_seen:
            reasons.append(
                f"本次定位会话尚未确认初始位姿 (initial_pose_seen=False){raw_xyyaw} —— "
                "机器狗当前不在默认起点脚印 (±0.35m/±10°) 内，请在 RViz 顶部点击绿色 '2D Pose Estimate' 箭头，在地图上拉动箭头使激光点云与墙体对齐"
            )
        if not reasons:
            reasons.append("map->odom 或 odom->base TF 坐标变换超时 (>2.0s)")
        return "；".join(reasons)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--timeout", type=float, default=8.0)
    parser.add_argument("--stable-seconds", type=float, default=0.0)
    parser.add_argument("--fixed-start", action="store_true")
    args = parser.parse_args()
    if not (math.isfinite(args.timeout) and args.timeout > 0
            and math.isfinite(args.stable_seconds) and 0 <= args.stable_seconds < args.timeout):
        parser.error("timeout must exceed the nonnegative stable window")
    expected = None
    if args.fixed_start:
        config = yaml.safe_load((Path(__file__).resolve().parent / "config" /
                                 "fixed_boot_pose.local.yaml").read_text())["fixed_boot_pose"]
        if not config.get("enabled") or config.get("validation") != "operator_aligned_stationary_scan_matching":
            parser.error("fixed boot pose is not validated")
        expected = (float(config["x_m"]), float(config["y_m"]), float(config["yaw_deg"]))
        if config.get("frame_id") != "map" or not all(math.isfinite(v) for v in expected):
            parser.error("fixed boot pose must contain finite coordinates in map")
    stable = StableReadiness(args.stable_seconds)
    rclpy.init()
    node = Check()
    try:
        deadline = time.monotonic() + args.timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            pose = node.result()
            ready = pose is not None and (expected is None or near_fixed_start(pose, expected))
            if stable.observe(ready, time.monotonic()):
                print(f"RETURN LOCALIZATION READY: map base=({pose[0]:+.3f},{pose[1]:+.3f},"
                      f"{pose[2]:+.1f}deg)")
                return 0
        print("RETURN LOCALIZATION UNAVAILABLE: keep the saved-map localization "
              "running; wait for fixed-start scan matching, or set the actual "
              "initial pose in RViz when starting elsewhere")
        print(f"[定位门禁阻断] {node.diagnose_cn()}")
        if expected is not None:
            print("FIXED START REQUIRED: current live pose must match the marked boot footprint; "
                  "a previous localization session elsewhere is not a valid fixed start")
        return 2
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
