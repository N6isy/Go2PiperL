"""Actual navigation callbacks, simulated futures only; no ROS or robot I/O."""

import ast
import math
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock

import pytest
from pickup_entry_handoff import confirmed_target
from return_arrival_policy import basket_arrival_verified
from basket_visual_handoff import HandoffGate

SOURCE = Path(__file__).resolve().parents[1] / 'return_payload_to_drop_zone.py'


def methods():
    tree = ast.parse(SOURCE.read_text())
    names = {'arrival_error', '_patrol_entry_handoff_ready', 'execute_navigation'}
    selected = [n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name in names]
    clock = NS(now=0.0)
    scope = {'confirmed_target': confirmed_target, 'basket_arrival_verified': basket_arrival_verified,
             'math': math, 'time': NS(monotonic=lambda: clock.now),
             'ComputePathToPose': NS(Goal=NS), 'NavigateToPose': NS(Goal=NS),
             'GoalStatus': NS(STATUS_SUCCEEDED=4, STATUS_CANCELED=5),
             'pose_samples': lambda path: path,
             'profile_route': lambda path: NS(length_m=0.8, reverse_m=0.0,
                                              direction_switches=0, first_direction='forward')}
    # Emulate callback delivery, not wall-clock or physical motion.
    def spin(node, predicate, timeout):
        for _ in range(4):
            clock.now += 0.2
            if predicate():
                return True
        return False
    scope['spin_until'] = spin
    exec(compile(ast.Module(body=selected, type_ignores=[]), str(SOURCE), 'exec'), scope)
    return scope, clock


def ready_future(value):
    return NS(done=lambda: True, result=lambda: value)


def node_and_scope(radius=0.4, yaw=math.pi, cancel_status=5, cancel_ends=True):
    scope, clock = methods()
    nav_result = NS(done=lambda: False, result=lambda: NS(status=cancel_status))
    def cancel():
        nav_result.done = lambda: cancel_ends
        return ready_future(NS())
    handle = NS(accepted=True, get_result_async=lambda: nav_result,
                cancel_goal_async=Mock(side_effect=cancel))
    path = NS(poses=[NS(pose=NS(position=NS(x=0.0, y=0.0)))])
    planner_handle = NS(accepted=True, get_result_async=lambda: ready_future(
        NS(status=4, result=NS(path=path))))
    node = NS(target=(0, 0, 0), patrol_entry_radius_m=radius,
              basket_arrival_tolerance_m=.25,
              patrol_entry_ready_since=None, _map_pose=lambda: (0.2, 0, yaw),
              required_arm_ready=lambda: True, final_state=None, final_detail='',
              basket_watcher=None, post_drop_empty=True, transport_boundary=[],
              _goal_pose=lambda **kwargs: NS(pose=NS(position=NS(x=0.,y=0.),
                  orientation=NS(x=0.,y=0.,z=0.,w=1.))),
              _point_inside_polygon=lambda *args: True,
              _transport_point_allowed=lambda *args: True,
              path_client=NS(send_goal_async=lambda goal: ready_future(planner_handle)),
              navigate_client=NS(send_goal_async=lambda goal: ready_future(handle)), cancel=Mock())
    node._patrol_entry_handoff_ready = lambda: scope['_patrol_entry_handoff_ready'](node)
    return node, scope, clock, handle


def test_entry_handoff_ignores_yaw_but_waits_for_stable_near_position():
    node, scope, clock, _ = node_and_scope()
    assert not node._patrol_entry_handoff_ready()
    clock.now = 0.31
    assert node._patrol_entry_handoff_ready()  # Even 180 degrees off is okay here.
    node._map_pose = lambda: (0.41, 0, 0)
    assert not node._patrol_entry_handoff_ready()
    assert node.patrol_entry_ready_since is None


@pytest.mark.parametrize('pose,arm', [(None, True), ((math.nan, 0, 0), True), ((0, 0, 0), False)])
def test_no_handoff_on_lost_localization_or_arm_fault(pose, arm):
    node, _, _, _ = node_and_scope()
    node._map_pose = lambda: pose
    node.required_arm_ready = lambda: arm
    assert not node._patrol_entry_handoff_ready()


def test_basket_has_no_coarse_entry_handoff():
    node, _, _, _ = node_and_scope(radius=None)
    assert not node._patrol_entry_handoff_ready()


@pytest.mark.parametrize('status,ends,expected', [(5, True, True), (4, True, True),
                                                 (6, True, False), (5, False, False)])
def test_navigation_is_canceled_and_confirmed_before_entry_handoff(status, ends, expected):
    node, scope, _, handle = node_and_scope(cancel_status=status, cancel_ends=ends)
    assert scope['execute_navigation'](node, 10) is expected
    handle.cancel_goal_async.assert_called_once()
    if expected:
        assert node.final_state == 'succeeded'
        assert node.active_goal_handle is None
        assert 'yaw not required' in node.final_detail
    else:
        assert node.final_state == 'handoff_cancel_failed'


def test_fault_during_cancellation_cannot_be_overwritten_as_success():
    node, scope, _, handle = node_and_scope()
    original = handle.cancel_goal_async.side_effect
    def cancel_with_fault():
        node.final_state = 'localization_stale'
        return original()
    handle.cancel_goal_async.side_effect = cancel_with_fault
    assert not scope['execute_navigation'](node, 10)
    assert node.final_state == 'localization_stale'


def test_post_cancel_position_rechecked():
    node, scope, _, handle = node_and_scope()
    original = handle.cancel_goal_async.side_effect
    def cancel_with_large_drift():
        node._map_pose = lambda: (0.6, 0, 0)
        return original()
    handle.cancel_goal_async.side_effect = cancel_with_large_drift
    assert not scope['execute_navigation'](node, 10)
    assert node.final_state == 'arrival_unverified'


def test_basket_success_still_requires_final_heading():
    node, scope, _, handle = node_and_scope(radius=None, yaw=math.pi)
    handle.get_result_async = lambda: ready_future(NS(status=4))
    assert not scope['execute_navigation'](node, 10)
    assert node.final_state == 'arrival_unverified'
    handle.cancel_goal_async.assert_not_called()


@pytest.mark.parametrize('distance,expected', [(.09,True),(.15,False)])
def test_basket_action_success_is_rechecked_at_ten_centimeters(distance, expected):
    node, scope, _, handle = node_and_scope(radius=None, yaw=0.)
    node.basket_arrival_tolerance_m = .10
    node._map_pose = lambda: (distance, 0., 0.)
    handle.get_result_async = lambda: ready_future(NS(status=4))
    assert scope['execute_navigation'](node, 10) is expected
    assert node.final_state == ('succeeded' if expected else 'arrival_unverified')


def test_tighter_map_arrival_does_not_delay_verified_early_visual_handoff():
    node, scope, _, handle = node_and_scope(radius=None, yaw=0.)
    node.basket_arrival_tolerance_m = .10
    node._map_pose = lambda: (.50, 0., 0.)
    node.basket_watcher = NS(error=None, ready=lambda *_: True,
                            detail=lambda: 'three fresh verified partial basket frames')
    assert scope['execute_navigation'](node, 10)
    assert node.final_state == 'visual_handoff'
    handle.cancel_goal_async.assert_called_once()


@pytest.mark.parametrize('partial', [False, True])
@pytest.mark.parametrize('depth,expected', [(.568, False), (.46, False),
                                           (.45, True), (.40, True), (.237, True)])
def test_return_client_uses_real_near_depth_gate_before_canceling_nav2(partial, depth, expected):
    node, scope, clock, handle = node_and_scope(radius=None, yaw=0.)
    node.basket_arrival_tolerance_m = .10
    node._map_pose = lambda: (.50, 0., 0.)
    gate = HandoffGate()
    cue = NS(near_depth_m=depth, bearing_deg=17.5, confidence=.9,
             narrow_side_fragment=partial, bbox_xyxy=(374, 0, 640, 277),
             mask=NS(shape=(480, 640)), safety_depth_m=.25)
    frame = 0
    def ready(distance, heading):
        nonlocal frame
        frame += 1
        # Fresh simulated image callbacks only: no camera, ROS or SDK I/O.
        gate.observe(frame, cue, clock.now)
        return gate.ready(distance, heading, clock.now)
    node.basket_watcher = NS(error=None, ready=ready,
                            detail=lambda: 'real handoff gate with simulated frames')
    assert scope['execute_navigation'](node, 10) is expected
    if expected:
        assert node.final_state == 'visual_handoff'
        handle.cancel_goal_async.assert_called_once()
        assert frame == 3
    else:
        assert node.final_state == 'failed'  # Simulated Nav2 stays pending.
        assert node.final_detail == 'Nav2 map goal timed out'
        handle.cancel_goal_async.assert_not_called()


def test_map_goal_success_still_allows_visual_stage_without_early_handoff():
    node, scope, _, handle = node_and_scope(radius=None, yaw=0.)
    node.basket_arrival_tolerance_m = .10
    node._map_pose = lambda: (.09, 0., 0.)
    node.basket_watcher = NS(error=None, ready=lambda *_: False)
    handle.get_result_async = lambda: ready_future(NS(status=4))
    assert scope['execute_navigation'](node, 10)
    assert node.final_state == 'succeeded'
    assert 'basket visual confirmation still required' in node.final_detail
    handle.cancel_goal_async.assert_not_called()


@pytest.mark.parametrize('status,expected', [(5, True), (4, True), (6, False)])
def test_vision_target_interrupts_entry_before_waypoint(tmp_path, status, expected):
    import json
    node, scope, _, handle = node_and_scope(cancel_status=status)
    node._map_pose = lambda: (2, 0, 0)  # Outside entry radius.
    node.pickup_watch_result = tmp_path/'watch.json'
    original = node.navigate_client.send_goal_async
    def send(goal):
        node.pickup_watch_result.write_text(json.dumps({'class_name': 'bowl',
            'confirmed_frames': 3, 'motion_output': False}))
        return original(goal)
    node.navigate_client.send_goal_async = send
    assert scope['execute_navigation'](node, 10) is expected
    handle.cancel_goal_async.assert_called_once()
    if expected:
        assert node.final_state == 'pickup_handoff'
        assert node.active_goal_handle is None


def test_invalid_watch_result_does_not_interrupt(tmp_path):
    for content in ('broken', '{"class_name":"bowl","confirmed_frames":2,"motion_output":false}',
                    '{"class_name":"bowl","confirmed_frames":3,"motion_output":true}'):
        path = tmp_path/'watch.json'
        path.write_text(content)
        assert confirmed_target(path) is None
