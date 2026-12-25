#!/usr/bin/env python3
"""Attended, bounded Go2 turn test; no navigation or translation command."""

import argparse
import json
import math
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from unitree_api.msg import Request
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2

from lidar_fault_record import write_lidar_record
from lidar_turn_clearance import odom_points_to_body, swept_footprint_clearance

from diagnose_avoidance_sport_move import Probe
from diagnose_unitree_sport_turn import angle_delta, yaw_from_unitree_quaternion


class TurnProbe(Probe):
    def __init__(self):
        super().__init__()
        self.external_move_at = 0.0
        self.cloud = None
        self.cloud_at = None
        self.cloud_pose = None
        self.cloud_stamp = None
        self.audit_minimum = float('inf')
        self.audit_count = 0
        self.create_subscription(Request, "/api/sport/request", self._watch_request,
                                 qos_profile_sensor_data)
        self.create_subscription(PointCloud2, '/utlidar/cloud_deskewed', self._cloud_callback,
                                 qos_profile_sensor_data)

    def _body_pose(self):
        return (*map(float, self.latest_state.position),
                yaw_from_unitree_quaternion(self.latest_state.imu_state.quaternion))

    def _cloud_callback(self, message):
        if self.latest_state is None or message.header.frame_id != 'odom':
            return
        try:
            points = point_cloud2.read_points_numpy(message, field_names=('x','y','z'), skip_nans=True)
        except (AssertionError, KeyError, TypeError, ValueError):
            return
        self.cloud = points[::4].copy()
        self.cloud_at = time.monotonic()
        self.cloud_pose = self._body_pose()
        self.cloud_stamp = (int(message.header.stamp.sec), int(message.header.stamp.nanosec))

    def audit_clearance(self, yaw_rate):
        if self.cloud is None or time.monotonic()-self.cloud_at > 1.5:
            raise RuntimeError('fresh odom radar cloud unavailable; no further MOVE')
        x,y,z,yaw = self._body_pose()
        points = odom_points_to_body(self.cloud, robot_x_m=x,robot_y_m=y,
                                    robot_z_m=z,robot_yaw_rad=yaw)
        gap = swept_footprint_clearance(points, turn_sign=yaw_rate, turn_degrees=97)
        self.audit_count += 1
        self.audit_minimum = min(self.audit_minimum, gap)
        return gap

    def save_audit(self, yaw_rate, reason):
        if self.cloud is None:
            return
        path = write_lidar_record(self.cloud, body_pose=self._body_pose(), cloud_pose=self.cloud_pose,
            metadata={'reason':reason, 'frame_id':'odom', 'cloud_stamp':self.cloud_stamp,
                      'cloud_age_s':time.monotonic()-self.cloud_at,
                      'state_age_s':time.monotonic()-self.latest_state_received,
                      'turn_sign':1 if yaw_rate > 0 else -1, 'remaining_degrees':97,
                      'minimum_clearance_m': None if not math.isfinite(self.audit_minimum) else self.audit_minimum})
        print(f'TURN LIDAR EVIDENCE: {path}',flush=True)

    def _watch_request(self, request):
        # The robot publishes regular Sport API 1034 status queries on this
        # topic. Counting DDS publishers would falsely classify them as a
        # competing motion controller. Reject actual other Move requests.
        if (int(request.header.identity.api_id) == 1008 and
                int(request.header.identity.id) not in self.move_request_ids):
            self.external_move_at = time.monotonic()


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--execute", action="store_true")
    parser.add_argument("--confirm", default="")
    parser.add_argument("--yaw-rate", type=float, default=-0.20)
    parser.add_argument('--lidar-audit', action='store_true',
                        help='keep the same 6 cm emergency radar guard and record evidence')
    args = parser.parse_args()
    if not args.execute or args.confirm != "GO2_ATTENDED_TURN_ONLY":
        parser.error("requires --execute --confirm GO2_ATTENDED_TURN_ONLY")
    if not math.isfinite(args.yaw_rate) or not 0.10 <= abs(args.yaw_rate) <= 0.20:
        parser.error("turn rate magnitude must be 0.10..0.20 rad/s")

    rclpy.init()
    node = TurnProbe()
    avoidance_lease = False
    motion_started = False
    result = 3
    try:
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline and (not node.feedback_ok() or
                                              node.publisher.get_subscription_count() < 1):
            rclpy.spin_once(node, timeout_sec=0.05)
        if not node.feedback_ok() or node.publisher.get_subscription_count() < 1:
            raise RuntimeError("fresh healthy Sport feedback or motion subscriber unavailable")
        if int(node.latest_state.mode) != 1:
            raise RuntimeError("Go2 is not in stationary balance-stand mode")
        watch_until = time.monotonic() + 2.0
        while time.monotonic() < watch_until:
            rclpy.spin_once(node, timeout_sec=0.05)
        if time.monotonic() - node.external_move_at < 2.0:
            raise RuntimeError("another Sport Move request was observed")
        if args.lidar_audit:
            gap = node.audit_clearance(args.yaw_rate)
            print(f'TURN RADAR PREFLIGHT: clearance={gap:.3f} m',flush=True)
            if gap < .12:
                raise RuntimeError('initial radar clearance below 12 cm; no MOVE')
        if not node.get_enabled():
            raise RuntimeError("independent avoidance was already OFF; refusing unowned switch state")
        avoidance_lease = True  # An RPC timeout can conceal an applied change.
        node.set_enabled(False)
        print("TURN-ONLY: independent avoidance OFF, readback verified; 3 second countdown", flush=True)
        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
        if not node.feedback_ok() or int(node.latest_state.mode) != 1:
            raise RuntimeError("Go2 feedback/posture changed before turn")

        initial_yaw = yaw_from_unitree_quaternion(node.latest_state.imu_state.quaternion)
        initial_xy = tuple(float(v) for v in node.latest_state.position[:2])
        end = time.monotonic() + 1.0
        next_send = 0.0
        motion_started = True
        while time.monotonic() < end:
            now = time.monotonic()
            if now - node.external_move_at < 2.0:
                raise RuntimeError("competing Sport Move request during turn")
            if not node.feedback_ok(allow_startup_transition=True):
                raise RuntimeError("feedback lost or unhealthy during turn: "
                                   + json.dumps(node.feedback_summary()))
            if args.lidar_audit and node.audit_clearance(args.yaw_rate) < .06:
                node.stop()
                motion_started = False
                node.save_audit(args.yaw_rate, 'lidar_obstacle_entered_turn_sweep')
                raise RuntimeError('turn radar clearance below 6 cm; STOP sent, evidence saved')
            if now >= next_send:
                node.move(0.0, args.yaw_rate)
                next_send = now + 0.05
            rclpy.spin_once(node, timeout_sec=0.01)
        node.stop()
        motion_started = False
        settle = time.monotonic() + 1.0
        while time.monotonic() < settle:
            rclpy.spin_once(node, timeout_sec=0.05)
        if not node.feedback_ok():
            raise RuntimeError("final Go2 feedback not healthy")
        yaw_deg = math.degrees(angle_delta(
            yaw_from_unitree_quaternion(node.latest_state.imu_state.quaternion), initial_yaw))
        drift_m = math.hypot(float(node.latest_state.position[0]) - initial_xy[0],
                             float(node.latest_state.position[1]) - initial_xy[1])
        print(f"TURN-ONLY RESULT: yaw={yaw_deg:+.1f} deg drift={drift_m:.3f} m "
              f"MOVE replies={node.move_reply_codes}", flush=True)
        if args.lidar_audit:
            print(f'TURN RADAR RESULT: checks={node.audit_count} minimum={node.audit_minimum:.3f} m',flush=True)
            node.save_audit(args.yaw_rate, 'short_turn_complete')
        result = 0 if yaw_deg * args.yaw_rate > 0 and abs(yaw_deg) >= 3.0 and drift_m <= 0.10 else 4
        if result:
            print("TURN-ONLY FAILED: insufficient/wrong-direction rotation or excessive drift", flush=True)
    except (RuntimeError, ValueError, KeyboardInterrupt) as error:
        print(f"TURN-ONLY STOPPED: {error}", flush=True)
    finally:
        if motion_started:
            node.stop()
        if avoidance_lease:
            try:
                node.set_enabled(True)
                print("INDEPENDENT_AVOIDANCE_RESTORED=true", flush=True)
            except Exception as error:
                print(f"CRITICAL: avoidance restoration unverified: {error}", flush=True)
                result = 5
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return result


if __name__ == "__main__":
    raise SystemExit(main())
