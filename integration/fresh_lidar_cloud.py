#!/usr/bin/env python3
"""Bound Go2 localization cloud work and never republish an old sensor frame.

The original cloud accumulator republishes the last 30-frame cloud at 50 Hz,
even when no new LiDAR frame has arrived. That can overload the laser-scan
converter and disguise a stopped LiDAR as a live topic. This node republishes
at most 5 Hz and only after a fresh raw frame has arrived. The onboard LiDAR
clock is offset from the host; receive time is used for the output ROS stamp.
No robot command topic is created here.
"""

from __future__ import annotations

from collections import deque
import json
import math
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String
from unitree_go.msg import SportModeState


SOURCE_TOPIC = "/utlidar/cloud_deskewed"
RL_SOURCE_TOPIC = "/utlidar/cloud"
RL_STATUS_TOPIC = "/go2_rl/status"
OUTPUT_TOPIC = "/basket_localization/fresh_cloud"
SPORT_TOPIC = "/lf/sportmodestate"
SOURCE_FRAME = "odom"
RL_BASE_FRAME = "base"
RL_LIDAR_XYZ = (0.28945, 0.0, -0.046825)
RL_LIDAR_RPY = (0.0, 2.8782, 0.0)
MAX_SOURCE_AGE_S = 0.35
RL_MAX_SOURCE_AGE_S = 0.65
RL_MAX_TF_AGE_S = 0.50
FREEZE_PITCH_DEG = 12.0
TURNING_SHORT_WINDOW_YAW_RPS = 0.12
# pointcloud_to_laserscan_node 硬要求 0.2~0.8m 高度带至少 30 个有效 LaserScan 格点；
# 实测 12 帧(~11800点)才能稳定过 30 束门槛，缩窗至 5 帧会导致 C++ 节点静默丢弃 /scan 引发 map->odom 超时，
# 因此站立期间必须始终保持 12 帧满窗不断流。
TURNING_MAX_CLOUDS = 12
RESUME_SETTLE_S = 0.50


def should_freeze_slam_scan(
    sport_mode: int | None,
    pitch_deg: float | None,
    state_age_s: float,
    yaw_speed_rps: float | None = None,
) -> bool:
    """仅在趴卧(mode 5/7)或大俯仰(|pitch|>=12°)时冻结激光；站立转弯绝不断流(改由短窗消重影)，防止 map->odom 超时打断 Nav2。"""
    _ = yaw_speed_rps
    if sport_mode is None or state_age_s > 1.5:
        return False
    if int(sport_mode) in (5, 7):
        return True
    if pitch_deg is not None and math.isfinite(pitch_deg) and abs(pitch_deg) >= FREEZE_PITCH_DEG:
        return True
    return False


def active_cloud_window_size(yaw_speed_rps: float | None, state_age_s: float) -> int:
    """站立转弯(|yaw_speed|>=0.12 rad/s)动态缩窗至 5 帧(~0.3s)消除旋转重影且保持 4Hz /scan 与 map->odom 不断流；静止/直行用 12 帧。"""
    if (
        yaw_speed_rps is not None
        and state_age_s <= 1.5
        and math.isfinite(yaw_speed_rps)
        and abs(yaw_speed_rps) >= TURNING_SHORT_WINDOW_YAW_RPS
    ):
        return TURNING_MAX_CLOUDS
    return 12


def cloud_signature(cloud: PointCloud2) -> tuple:
    return (
        cloud.header.frame_id,
        cloud.point_step,
        cloud.is_bigendian,
        tuple((field.name, field.offset, field.datatype, field.count) for field in cloud.fields),
    )


def merge_recent_clouds(clouds: tuple[PointCloud2, ...], stamp) -> PointCloud2:
    if not clouds:
        raise ValueError("no LiDAR clouds available")
    signature = cloud_signature(clouds[-1])
    if signature[0] != SOURCE_FRAME:
        raise ValueError("raw LiDAR cloud is not in the odom frame")
    for cloud in clouds:
        if cloud_signature(cloud) != signature:
            raise ValueError("LiDAR cloud layout changed inside the merge window")
        if cloud.height != 1 or cloud.row_step != cloud.width * cloud.point_step:
            raise ValueError("LiDAR cloud must be an unpadded single row")
        if len(cloud.data) != cloud.row_step:
            raise ValueError("LiDAR cloud data length does not match its dimensions")

    result = PointCloud2()
    result.header.frame_id = SOURCE_FRAME
    result.header.stamp = stamp
    result.height = 1
    result.width = sum(cloud.width for cloud in clouds)
    result.fields = clouds[-1].fields
    result.is_bigendian = clouds[-1].is_bigendian
    result.point_step = clouds[-1].point_step
    result.row_step = result.width * result.point_step
    result.is_dense = all(cloud.is_dense for cloud in clouds)
    result.data = b"".join(bytes(cloud.data) for cloud in clouds)
    return result


def should_freeze_slam_scan_rl(
    fsm: int | None,
    pitch_deg: float | None,
    state_age_s: float,
) -> bool:
    """RL 模式激光冻结判定：PASSIVE/SIT_DOWN/ESTOP、状态超时(>1.5s)或 |pitch|>=12° 时冻结（趴地保护优先）。"""
    if fsm is None or state_age_s > 1.5:
        return True
    if int(fsm) in (0, 3, 4):
        return True
    if pitch_deg is not None and math.isfinite(pitch_deg) and abs(pitch_deg) >= FREEZE_PITCH_DEG:
        return True
    return False


def _quat_xyzw_to_rot_matrix(quat_xyzw: tuple[float, float, float, float]) -> np.ndarray:
    x, y, z, w = (float(v) for v in quat_xyzw)
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if not math.isfinite(norm) or norm < 1.0e-8:
        raise ValueError("invalid quaternion for point cloud transform")
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    return np.array(
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
            [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
            [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
        ],
        dtype=np.float32,
    )


def _rpy_to_rot_matrix(rpy: tuple[float, float, float]) -> np.ndarray:
    """URDF fixed-axis XYZ (intrinsic ZYX) rotation matrix."""
    r, p, y = (float(v) for v in rpy)
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]], dtype=np.float32)
    ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]], dtype=np.float32)
    rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]], dtype=np.float32)
    return (rz @ ry @ rx).astype(np.float32)


def compose_odom_from_lidar(
    odom_t_base: tuple[float, float, float],
    odom_q_base_xyzw: tuple[float, float, float, float],
    lidar_xyz: tuple[float, float, float] = RL_LIDAR_XYZ,
    lidar_rpy: tuple[float, float, float] = RL_LIDAR_RPY,
) -> tuple[np.ndarray, np.ndarray]:
    """Compose T_{odom<-base} @ T_{base<-lidar} using factory Go2 radar mount extrinsics."""
    r_ob = _quat_xyzw_to_rot_matrix(odom_q_base_xyzw)
    t_ob = np.array(odom_t_base, dtype=np.float32)
    r_bl = _rpy_to_rot_matrix(lidar_rpy)
    t_bl = np.array(lidar_xyz, dtype=np.float32)
    return (r_ob @ r_bl).astype(np.float32), (r_ob @ t_bl + t_ob).astype(np.float32)


def transform_cloud_xyz_to_odom(
    cloud: PointCloud2,
    translation: tuple[float, float, float],
    quat_xyzw: tuple[float, float, float, float],
    *,
    lidar_xyz: tuple[float, float, float] | None = None,
    lidar_rpy: tuple[float, float, float] | None = None,
) -> PointCloud2:
    """Transform little-endian point_step==32 PointCloud2 XYZ into odom while preserving all other bytes."""
    if cloud.point_step != 32 or cloud.is_bigendian:
        raise ValueError("RL cloud transform requires little-endian point_step==32")
    if cloud.height != 1 or cloud.row_step != cloud.width * cloud.point_step:
        raise ValueError("LiDAR cloud must be an unpadded single row")
    raw = bytes(cloud.data)
    if len(raw) != cloud.row_step:
        raise ValueError("LiDAR cloud data length does not match its dimensions")
    n = int(cloud.width)
    out_buf = np.frombuffer(raw, dtype=np.uint8).copy()
    if n > 0:
        pts_u8 = out_buf.reshape(n, 32)
        xyz = np.ascontiguousarray(pts_u8[:, :12]).view(np.float32).reshape(n, 3)
        if lidar_xyz is not None or lidar_rpy is not None:
            rot, t = compose_odom_from_lidar(
                translation,
                quat_xyzw,
                RL_LIDAR_XYZ if lidar_xyz is None else lidar_xyz,
                RL_LIDAR_RPY if lidar_rpy is None else lidar_rpy,
            )
        else:
            rot = _quat_xyzw_to_rot_matrix(quat_xyzw)
            t = np.array(translation, dtype=np.float32)
        transformed = xyz @ rot.T + t
        pts_u8[:, :12] = transformed.view(np.uint8).reshape(n, 12)
    result = PointCloud2()
    result.header.stamp = cloud.header.stamp
    result.header.frame_id = SOURCE_FRAME
    result.height = 1
    result.width = n
    result.fields = cloud.fields
    result.is_bigendian = False
    result.point_step = 32
    result.row_step = cloud.row_step
    result.is_dense = cloud.is_dense
    result.data = out_buf.tobytes()
    return result


class FreshLidarCloud(Node):
    def __init__(self) -> None:
        super().__init__("basket_localization_fresh_cloud")
        self.declare_parameter("rl_mode", False)
        self.rl_mode = bool(self.get_parameter("rl_mode").value)
        self.max_source_age_s = RL_MAX_SOURCE_AGE_S if self.rl_mode else MAX_SOURCE_AGE_S
        # The converter requires at least 30 occupied LaserScan bins. Three
        # sparse Go2 frames produced only 6..28; twelve retain sub-second
        # history without recreating the original 30-frame/50-Hz overload.
        self.clouds: deque[PointCloud2] = deque(maxlen=12)
        self.last_received_at = 0.0
        self.received_count = 0
        self.published_count = 0
        self.last_source_stamp = None
        self.sport_mode: int | None = None
        self.sport_pitch_deg: float | None = None
        self.sport_yaw_speed_rps: float | None = None
        self.sport_received_at = 0.0
        self.rl_fsm: int | None = None
        self.rl_pitch_deg: float | None = None
        self.rl_yaw_speed_rps: float | None = None
        self.rl_received_at = 0.0
        self.frozen_active = False
        self.unfrozen_since = 0.0
        self.tf_buffer = None
        self.tf_listener = None
        # The existing C++ pointcloud_to_laserscan subscriber explicitly
        # requests RELIABLE. A best-effort publisher is DDS-incompatible.
        output_qos = QoSProfile(depth=4)
        output_qos.reliability = ReliabilityPolicy.RELIABLE
        self.publisher = self.create_publisher(PointCloud2, OUTPUT_TOPIC, output_qos)
        if self.rl_mode:
            from tf2_ros import Buffer, TransformListener

            self.tf_buffer = Buffer()
            self.tf_listener = TransformListener(self.tf_buffer, self)
            self.create_subscription(
                PointCloud2, RL_SOURCE_TOPIC, self.on_cloud, qos_profile_sensor_data
            )
            self.create_subscription(
                String, RL_STATUS_TOPIC, self.on_rl_status, 10
            )
        else:
            self.create_subscription(
                PointCloud2, SOURCE_TOPIC, self.on_cloud, qos_profile_sensor_data
            )
            self.create_subscription(
                SportModeState, SPORT_TOPIC, self.on_sport, qos_profile_sensor_data
            )
        self.create_timer(0.25, self.publish_if_fresh)

    def on_rl_status(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
            self.rl_fsm = int(data["fsm"]) if data.get("fsm") is not None else None
            pitch = data.get("pitch_deg")
            self.rl_pitch_deg = float(pitch) if pitch is not None else None
            yr = data.get("yaw_rate_rps")
            self.rl_yaw_speed_rps = abs(float(yr)) if yr is not None else None
            self.rl_received_at = time.monotonic()
        except Exception:
            return

    def on_sport(self, msg: SportModeState) -> None:
        self.sport_mode = int(msg.mode)
        try:
            self.sport_pitch_deg = math.degrees(float(msg.imu_state.rpy[1]))
        except Exception:
            self.sport_pitch_deg = None
        try:
            ys = abs(float(getattr(msg, "yaw_speed", 0.0)))
            gyro = getattr(msg.imu_state, "gyroscope", ())
            gz = abs(float(gyro[2])) if len(gyro) >= 3 else 0.0
            self.sport_yaw_speed_rps = max(ys, gz)
        except Exception:
            self.sport_yaw_speed_rps = None
        self.sport_received_at = time.monotonic()

    def _is_frozen_now(self, now: float) -> bool:
        if getattr(self, "rl_mode", False):
            age = (now - self.rl_received_at) if self.rl_received_at > 0.0 else 999.0
            raw_freeze = should_freeze_slam_scan_rl(self.rl_fsm, self.rl_pitch_deg, age)
            mode_label = f"rl_fsm={self.rl_fsm}"
            pitch_val = self.rl_pitch_deg or 0.0
            yaw_val = self.rl_yaw_speed_rps or 0.0
        else:
            age = (now - self.sport_received_at) if self.sport_received_at > 0.0 else 999.0
            raw_freeze = should_freeze_slam_scan(
                self.sport_mode, self.sport_pitch_deg, age, self.sport_yaw_speed_rps
            )
            mode_label = f"mode={self.sport_mode}"
            pitch_val = self.sport_pitch_deg or 0.0
            yaw_val = self.sport_yaw_speed_rps or 0.0
        if raw_freeze:
            if not self.frozen_active:
                self.get_logger().info(
                    f"Go2 处于趴卧/大俯仰/快速旋转态 ({mode_label}, "
                    f"pitch={pitch_val:.1f}deg, "
                    f"yaw_rate={yaw_val:.2f}rad/s)，"
                    "暂时冻结 SLAM 激光输入以防旋转重影拖漂定位"
                )
            self.frozen_active = True
            self.unfrozen_since = 0.0
            self.clouds.clear()
            return True
        if self.frozen_active:
            if self.unfrozen_since == 0.0:
                self.unfrozen_since = now
            if now - self.unfrozen_since < RESUME_SETTLE_S:
                self.clouds.clear()
                return True
            self.frozen_active = False
            self.get_logger().info(
                f"Go2 已恢复平稳站立/慢速直行 ({mode_label})，恢复干净 SLAM 激光定位输入"
            )
        return False

    def on_cloud(self, cloud: PointCloud2) -> None:
        stamp = (cloud.header.stamp.sec, cloud.header.stamp.nanosec)
        # Duplicate/older retransmissions must not refresh the receive-age
        # gate or mix old geometry into the latest scan.
        if self.last_source_stamp is not None and stamp <= self.last_source_stamp:
            return
        now = time.monotonic()
        freeze_fn = getattr(self, "_is_frozen_now", None)
        if callable(freeze_fn) and freeze_fn(now):
            self.last_source_stamp = stamp
            return
        if getattr(self, "rl_mode", False):
            if self.tf_buffer is None or cloud.header.frame_id == "":
                return
            try:
                tf = self.tf_buffer.lookup_transform(SOURCE_FRAME, RL_BASE_FRAME, Time())
                tf_age = abs((self.get_clock().now() - Time.from_msg(tf.header.stamp)).nanoseconds) * 1e-9
                if tf_age > RL_MAX_TF_AGE_S:
                    return
                tr = tf.transform.translation
                rot = tf.transform.rotation
                cloud = transform_cloud_xyz_to_odom(
                    cloud,
                    (tr.x, tr.y, tr.z),
                    (rot.x, rot.y, rot.z, rot.w),
                    lidar_xyz=RL_LIDAR_XYZ,
                    lidar_rpy=RL_LIDAR_RPY,
                )
            except Exception:
                return
        max_age = getattr(self, "max_source_age_s", MAX_SOURCE_AGE_S)
        if self.last_received_at and now - self.last_received_at > max_age:
            # A gap invalidates the previous accumulation window. The first
            # returning frame is fresh; the pre-gap eleven frames are not.
            self.clouds.clear()
        self.last_source_stamp = stamp
        self.clouds.append(cloud)
        self.last_received_at = now
        self.received_count += 1

    def publish_if_fresh(self) -> None:
        now = time.monotonic()
        if self._is_frozen_now(now):
            return
        if not self.clouds or self.received_count == self.published_count:
            return
        max_age = getattr(self, "max_source_age_s", MAX_SOURCE_AGE_S)
        if now - self.last_received_at > max_age:
            self.get_logger().warning("Raw LiDAR is stale; no scan input published")
            return
        try:
            age = (now - self.sport_received_at) if self.sport_received_at > 0.0 else 999.0
            win = active_cloud_window_size(self.sport_yaw_speed_rps, age)
            recent = tuple(self.clouds)[-win:]
            output = merge_recent_clouds(
                recent, self.get_clock().now().to_msg()
            )
        except ValueError as error:
            self.get_logger().warning(str(error))
            self.clouds.clear()
            return
        self.publisher.publish(output)
        self.published_count = self.received_count


def main() -> None:
    rclpy.init()
    node = FreshLidarCloud()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
