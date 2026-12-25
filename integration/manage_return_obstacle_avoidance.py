#!/usr/bin/env python3
"""Manage the independent Go2 obstacle-avoidance switch for attended return tests.

This is not Sport FreeAvoid (API 2048).  It uses the separate
/api/obstacles_avoid SwitchGet/SwitchSet service with readback.
"""

import argparse
import time

import rclpy

from diagnose_avoidance_sport_move import Probe


def wait_sport_ready(node, timeout_s=20.0):
    deadline = time.monotonic() + timeout_s
    while node.publisher.get_subscription_count() < 1:
        if time.monotonic() >= deadline:
            raise RuntimeError('Sport subscriber unavailable; FreeAvoid not changed')
        rclpy.spin_once(node, timeout_sec=.05)


def stop_until_stationary(node, timeout_s=3.5):
    """等待 Sport 订阅者就绪后连续发 STOPMOVE，直到实测 mode==1 且速度接近 0。"""
    wait_sport_ready(node, timeout_s=min(12.0, max(5.0, timeout_s * 3.0)))
    deadline = time.monotonic() + timeout_s
    stationary_streak = 0
    while rclpy.ok() and time.monotonic() < deadline:
        node.publish_request(1003, {})
        rclpy.spin_once(node, timeout_sec=0.06)
        state = getattr(node, "latest_state", None)
        state_at = float(getattr(node, "latest_state_received", 0.0))
        if state is not None and (time.monotonic() - state_at) <= 0.6:
            vx = float(state.velocity[0]) if len(state.velocity) >= 1 else 0.0
            vy = float(state.velocity[1]) if len(state.velocity) >= 2 else 0.0
            speed = (vx * vx + vy * vy) ** 0.5
            if int(state.mode) == 6:
                node.publish_request(1002, {})
                stationary_streak = 0
            elif int(state.mode) == 1 and speed <= 0.04:
                stationary_streak += 1
                if stationary_streak >= 2:
                    return True
            else:
                stationary_streak = 0
    return False


def request_freeavoid_off(node, timeout_s=20.0):
    """Reuse discovered Sport endpoints; emit only idempotent API 2048."""
    wait_sport_ready(node, timeout_s)
    for _ in range(3):
        node.publish_request(2048, {'data': False})
        rclpy.spin_once(node, timeout_sec=.1)
    print('FREEAVOID_OFF_REQUESTED: three mode requests; no movement/posture request', flush=True)


def restore_after_stop(node: Probe) -> None:
    """Restore avoidance without assuming that a timed-out setter was ignored.

    A failed SwitchSet may already have taken effect. Read back before any
    retry; if that readback is unavailable, fail closed for operator review.
    """
    for attempt in range(2):
        try:
            node.set_enabled(True)
            return
        except RuntimeError as set_error:
            try:
                if node.get_enabled():
                    return
            except RuntimeError as read_error:
                raise RuntimeError(
                    f"avoidance restoration unverified after SwitchSet error "
                    f"({set_error}) and SwitchGet error ({read_error})"
                ) from read_error
            if attempt == 1:
                raise RuntimeError(
                    f"avoidance remains OFF after two verified restore attempts: {set_error}"
                ) from set_error


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("operation", choices=("assert-on", "disable", "prepare-disable", "handoff", "stop-only", "stop-and-restore"))
    parser.add_argument("--confirm", required=True)
    args = parser.parse_args()
    required = {
        "assert-on": "ATTENDED_RETURN_PREFLIGHT",
        "disable": "ATTENDED_RETURN_AVOIDANCE_OFF",
        "prepare-disable": "ATTENDED_RETURN_AVOIDANCE_OFF",
        "stop-only": "STOP_BEFORE_VISUAL_HANDOFF",
        "handoff": "STOP_BEFORE_VISUAL_HANDOFF",
        "stop-and-restore": "RESTORE_AVOIDANCE_AND_STOP",
    }[args.operation]
    if args.confirm != required:
        parser.error(f"{args.operation} requires --confirm {required}")

    rclpy.init()
    node = Probe()
    try:
        if args.operation == 'handoff':
            stopped = stop_until_stationary(node)
            print(f'STOPMOVE_SENT_BEFORE_VISUAL_HANDOFF stationary={stopped}', flush=True)
            request_freeavoid_off(node)
            return 0
        if args.operation == "stop-only":
            stopped = stop_until_stationary(node)
            print(f"STOPMOVE_SENT_BEFORE_VISUAL_HANDOFF stationary={stopped}", flush=True)
            return 0
        if args.operation == "stop-and-restore":
            # Always verify DDS discovery and stop into stationary mode=1 BEFORE
            # re-enabling independent avoidance, then reinforce STOPMOVE once more.
            stopped = stop_until_stationary(node)
            node.wait_service_ready()
            restore_after_stop(node)
            stop_until_stationary(node, timeout_s=1.2)
            print(
                f"STOPMOVE_SENT; INDEPENDENT_AVOIDANCE_RESTORED=true (stationary={stopped})",
                flush=True,
            )
            return 0

        # A request reader alone does not mean this newly created client can
        # receive replies yet. Query only after bidirectional DDS discovery.
        node.wait_service_ready()

        if args.operation in ("disable", "prepare-disable"):
            deadline = time.monotonic() + 5.0
            while time.monotonic() < deadline and not node.feedback_ok():
                rclpy.spin_once(node, timeout_sec=0.05)
            if not node.feedback_ok():
                raise RuntimeError("Go2 feedback not fresh/healthy; avoidance unchanged")
            if int(node.latest_state.mode) != 1:
                raise RuntimeError("Go2 is not in stationary balance-stand mode; avoidance unchanged")
        enabled = node.get_enabled()
        if not enabled:
            raise RuntimeError("independent avoidance is already OFF; refusing to assume ownership")
        if args.operation == "assert-on":
            print("INDEPENDENT_AVOIDANCE_BASELINE=true", flush=True)
            return 0

        print('INDEPENDENT_AVOIDANCE_BASELINE=true', flush=True)
        if args.operation == 'prepare-disable':
            request_freeavoid_off(node)

        try:
            node.set_enabled(False)
        except Exception as switch_error:
            # A timed-out setter may still have reached the robot.
            node.stop()
            try:
                restore_after_stop(node)
            except Exception as restore_error:
                raise RuntimeError(f'disable failed: {switch_error}; restoration failed: {restore_error}') from switch_error
            raise
        print("INDEPENDENT_AVOIDANCE_TEMPORARILY_OFF_READBACK=true", flush=True)
        return 0
    except (RuntimeError, ValueError) as error:
        print(f"RETURN_AVOIDANCE_GUARD_FAILED: {error}", flush=True)
        return 2
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
