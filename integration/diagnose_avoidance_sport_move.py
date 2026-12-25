#!/usr/bin/env python3
"""Attended one-second Sport probe with a verified avoidance configuration."""
import argparse
import json
import math
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from unitree_api.msg import Request, Response

from diagnose_unitree_sport_turn import DirectSportTurn, yaw_from_unitree_quaternion


def diagnostic_speed(reverse):
    return -0.10 if reverse else 0.10


def has_directional_progress(forward_m, reverse):
    return (-forward_m if reverse else forward_m) >= 0.02


class AvoidanceReplyTimeout(RuntimeError):
    """The request may have applied; only a fresh readback can resolve it."""


class Probe(DirectSportTurn):
    def __init__(self):
        super().__init__()
        self.avoid_pub = self.create_publisher(Request, '/api/obstacles_avoid/request', 10)
        self.replies = {}
        self.pending = {}
        self.avoid_response_sub = self.create_subscription(
            Response, '/api/obstacles_avoid/response', self.reply,
            qos_profile_sensor_data)
        self.response_count = 0

    def wait_service_ready(self, timeout_s=8.0):
        """Wait for request matching and response publisher discovery.

        Humble exposes response discovery through Node.count_publishers,
        not Subscription.get_publisher_count. The RPC still verifies the
        actual reply; graph discovery alone never confirms switch state.
        """
        deadline = time.monotonic() + timeout_s
        ready_since = None
        while rclpy.ok() and time.monotonic() < deadline:
            requests = self.avoid_pub.get_subscription_count()
            responses = self.count_publishers('/api/obstacles_avoid/response')
            now = time.monotonic()
            if requests > 0 and responses > 0:
                if ready_since is None:
                    ready_since = now
                if now - ready_since >= 0.30:
                    return
            else:
                ready_since = None
            rclpy.spin_once(self, timeout_sec=0.05)
        raise RuntimeError(
            'avoidance DDS discovery incomplete: '
            f'request_subscribers={self.avoid_pub.get_subscription_count()} '
            f"response_publishers={self.count_publishers('/api/obstacles_avoid/response')}; "
            'no switch request sent')

    def reply(self, message):
        self.response_count += 1
        key = message.header.identity.id
        if self.pending.get(key) == message.header.identity.api_id:
            self.replies[key] = message

    def rpc(self, api_id, payload):
        request = Request()
        request.header.identity.id = time.monotonic_ns()
        request.header.identity.api_id = api_id
        request.parameter = json.dumps(payload)
        key = request.header.identity.id
        self.pending[key] = api_id
        self.avoid_pub.publish(request)
        end = time.monotonic() + 2.0
        while key not in self.replies and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
        result = self.replies.pop(key, None)
        self.pending.pop(key, None)
        if result is None:
            raise AvoidanceReplyTimeout(
                f'avoidance API {api_id} reply timeout: request_id={key} '
                f'request_subscribers={self.avoid_pub.get_subscription_count()} '
                f"response_publishers={self.count_publishers('/api/obstacles_avoid/response')} "
                f'total_response_frames={self.response_count}')
        if result.header.status.code != 0:
            raise RuntimeError(f'avoidance API {api_id} rejected: code={result.header.status.code}')
        return result.data

    def get_enabled(self):
        # SwitchGet is read-only and safe to retry while DDS discovers
        # the board's response publisher after a fresh Nav2 startup. Never
        # apply this retry policy to SwitchSet: its timeout may conceal an
        # already-applied state change.
        last_error = None
        for _ in range(3):
            try:
                value = json.loads(self.rpc(1002, {})).get('enable')
                if not isinstance(value, bool):
                    raise RuntimeError('invalid avoidance switch response')
                return value
            except RuntimeError as error:
                last_error = error
                rclpy.spin_once(self, timeout_sec=0.20)
        raise RuntimeError(f'avoidance SwitchGet failed after 3 attempts: {last_error}')

    def set_enabled(self, enabled):
        try:
            self.rpc(1001, {'enable': enabled})
        except AvoidanceReplyTimeout as error:
            # Never repeat SwitchSet after a lost reply. Distinct, matched
            # read-only replies must confirm the desired state instead.
            try:
                confirmed = self.get_enabled() == enabled and self.get_enabled() == enabled
            except RuntimeError as read_error:
                raise RuntimeError(f'{error}; readback unavailable: {read_error}') from error
            if not confirmed:
                raise RuntimeError(f'{error}; desired state not confirmed') from error
            print(f'AVOIDANCE SET REPLY LOST; two fresh readbacks confirm enable={enabled}', flush=True)
            return
        if self.get_enabled() != enabled:
            raise RuntimeError('avoidance switch readback mismatch')

    def feedback_ok(self, *, allow_startup_transition=False):
        state = self.latest_state
        return (state is not None and time.monotonic() - self.latest_state_received < 0.5
                and (state.error_code == 0 or
                     (allow_startup_transition and state.error_code == 2 and state.mode == 3))
                and all(math.isfinite(v) for v in state.position)
                and all(math.isfinite(v) and abs(v) < 0.25 for v in state.imu_state.rpy[:2]))

    def feedback_summary(self):
        state = self.latest_state
        return {'age_s': float(time.monotonic() - self.latest_state_received),
                'error_code': None if state is None else int(state.error_code),
                'mode': None if state is None else int(state.mode),
                'gait_type': None if state is None else int(state.gait_type),
                'rpy': None if state is None else [float(v) for v in state.imu_state.rpy],
                'position': None if state is None else [float(v) for v in state.position],
                'velocity': None if state is None else [float(v) for v in state.velocity],
                'foot_force': None if state is None else [int(v) for v in state.foot_force],
                'move_requests': len(self.move_request_ids),
                'matched_reply_codes': dict(self.move_reply_codes)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--confirm', required=True,
                        choices=['ATTENDED_TEMP_AVOID_OFF', 'ATTENDED_KEEP_AVOID_ON',
                                 'ATTENDED_TEMP_AVOID_OFF_REVERSE'])
    parser.add_argument('--keep-avoidance', action='store_true',
                        help='leave an already-enabled avoidance switch ON for a control test')
    parser.add_argument('--reverse', action='store_true',
                        help='one-second straight -0.10 m/s reverse diagnostic')
    args = parser.parse_args()
    required_confirmation = ('ATTENDED_KEEP_AVOID_ON' if args.keep_avoidance else
                             'ATTENDED_TEMP_AVOID_OFF_REVERSE' if args.reverse else
                             'ATTENDED_TEMP_AVOID_OFF')
    if args.confirm != required_confirmation:
        parser.error('--confirm must match the chosen avoidance mode')
    rclpy.init()
    node = Probe()
    original = None
    restore_needed = False
    motion_started = False
    code = 3
    try:
        end = time.monotonic() + 4.0
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.05)
        if not node.feedback_ok() or not node.publisher.get_subscription_count():
            raise RuntimeError('missing fresh healthy Sport feedback/subscriber; no switch or motion')
        print('PRE_MOTION_FEEDBACK=' + json.dumps(node.feedback_summary()), flush=True)
        original = node.get_enabled()
        print(f'ORIGINAL_AVOIDANCE={original}', flush=True)
        if not original:
            raise RuntimeError('avoidance was already OFF; refusing diagnostic without restore baseline')
        if args.keep_avoidance:
            if not original:
                raise RuntimeError('avoidance was already OFF; refusing keep-avoidance control test')
            print('AVOIDANCE_LEFT_ON; 3 second countdown', flush=True)
        else:
            restore_needed = True  # Set before sending: reply timeout can hide an applied setter.
            node.set_enabled(False)
            print('AVOIDANCE_OFF_READBACK_VERIFIED; 3 second countdown', flush=True)
        end = time.monotonic() + 3.0
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.05)
        if not node.feedback_ok():
            raise RuntimeError('feedback stale or unhealthy before motion')
        initial = list(node.latest_state.position)
        yaw = yaw_from_unitree_quaternion(node.latest_state.imu_state.quaternion)
        end = time.monotonic() + 1.0
        next_send = 0.0
        motion_started = True
        observed_startup_transition = False
        while time.monotonic() < end:
            now = time.monotonic()
            # On this Go2, a supervised remote-control walk showed a brief
            # code=2/mode=3 transition before code=0 while motion succeeded.
            # Accept it only inside this one-second diagnostic, never as a
            # blanket exemption for full navigation or other error values.
            if not node.feedback_ok(allow_startup_transition=True):
                raise RuntimeError('feedback lost or unhealthy during motion: '
                                   + json.dumps(node.feedback_summary()))
            if node.latest_state.error_code == 2:
                observed_startup_transition = True
            if math.hypot(node.latest_state.position[0] - initial[0],
                          node.latest_state.position[1] - initial[1]) >= 0.12:
                break
            if now >= next_send:
                node.move(diagnostic_speed(args.reverse), 0.0)
                next_send = now + 0.05
            rclpy.spin_once(node, timeout_sec=0.01)
        node.stop()
        end = time.monotonic() + 1.5
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.05)
        if not node.feedback_ok():
            raise RuntimeError('final feedback did not recover to code=0; motion outcome unverified: '
                               + json.dumps(node.feedback_summary()))
        dx = node.latest_state.position[0] - initial[0]
        dy = node.latest_state.position[1] - initial[1]
        forward = math.cos(yaw) * dx + math.sin(yaw) * dy
        cross = -math.sin(yaw) * dx + math.cos(yaw) * dy
        print(json.dumps({'direction': 'reverse' if args.reverse else 'forward',
                          'forward_m': forward, 'cross_m': cross,
                          'observed_code2_mode3_startup': observed_startup_transition,
                          'move_requests': len(node.move_request_ids),
                          'matched_reply_codes': node.move_reply_codes}), flush=True)
        code = 0 if has_directional_progress(forward, args.reverse) else 4
    except (RuntimeError, ValueError, KeyboardInterrupt) as error:
        print(f'PROBE_STOPPED: {error}', flush=True)
        print('FEEDBACK_SNAPSHOT=' + json.dumps(node.feedback_summary()), flush=True)
    finally:
        try:
            if motion_started:
                node.stop()
        finally:
            if restore_needed:
                try:
                    from manage_return_obstacle_avoidance import restore_after_stop
                    restore_after_stop(node)
                    print('ORIGINAL_AVOIDANCE_RESTORED_AND_VERIFIED=True', flush=True)
                except RuntimeError as error:
                    print(f'RESTORE_FAILED: {error}', flush=True)
                    print('WARNING: AVOIDANCE RESTORATION UNVERIFIED; do not resume navigation', flush=True)
                    code = 5
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
    return code


if __name__ == '__main__':
    raise SystemExit(main())
