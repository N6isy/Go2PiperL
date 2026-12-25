"""Offline-only SDK waypoint adapter and progress wiring tests."""
import math
from dataclasses import replace
from pathlib import Path

import pytest

from test_tabletop_hover import fixture
from piper_l_task.bench_failure import TrackingDeviation
from piper_l_task.sdk_checked_waypoints import arrival_evidence
from piper_l_task.task_progress import AppendedLines, progress_line


def prepared():
    rig, policy, plan = fixture()
    plan['execution_mode'] = 'timed_stream'
    policy.use_sdk_checked_waypoints = True
    return rig, policy, plan


def test_sdk_waypoints_follow_reviewed_multi_axis_polyline_and_hold():
    rig, policy, plan = prepared()
    policy.hover(plan)
    assert len(rig.targets) > 20  # never collapse a multi-axis path to one final command
    assert rig.targets[-1] == pytest.approx(plan['goal_joints_rad'])
    assert 'SDK_CHECKED_WAYPOINTS_SELECTED' in rig.events
    assert 'SDK_WAYPOINT_ARRIVAL_VERIFIED' in rig.events
    assert rig.events[-1] == 'TABLETOP_NO_CONTACT_HOVER_HELD'
    for a, b in zip(rig.targets, rig.targets[1:]):
        assert max(abs(x-y) for x,y in zip(a,b)) <= math.radians(.051)


@pytest.mark.parametrize('phase', ['descent', 'lift', 'carry'])
@pytest.mark.parametrize('case', ['ready', 'stale', 'wrong_path'])
def test_prepared_path_reuses_exact_schedule_and_needs_live_feedback(monkeypatch,phase,case):
    from piper_l_task import sdk_checked_waypoints as sdk
    from piper_l_task.near_zero_feedback import NearZeroReference
    rig,policy,plan=prepared()
    start=plan['start_joints_rad']
    goals=plan['command_joints_rad']
    policy.stream_phase=phase
    warm=sdk.prepare_waypoints(start,goals,policy.speed_percent,policy.stream_phase)
    policy.prepared_sdk_paths={phase:warm}
    snapshot=rig.read('initial')
    policy.reference=NearZeroReference(snapshot)

    def unexpected_retiming(*args):
        pytest.fail('retiming ran inside live descent')

    monkeypatch.setattr(sdk,'reference',unexpected_retiming)
    if case=='ready':
        sdk.follow(policy,start,goals,snapshot)
        assert tuple(tuple(q) for q in rig.targets)==warm.schedule
    elif case=='stale':
        def stale(phase):
            raise RuntimeError('per-source feedback timeout')
        policy.read=stale
        with pytest.raises(RuntimeError,match='per-source feedback timeout'):
            sdk.follow(policy,start,goals,snapshot)
        assert not rig.targets
    else:
        with pytest.raises(ValueError,match='prepared SDK trajectory differs'):
            sdk.follow(policy,start,goals[:1],snapshot)
        assert not rig.targets


def test_sdk_no_contact_uses_reviewed_rgbd_plan_not_async_http_probe():
    rig, policy, plan = prepared()
    # Simulates the real incident: the already validated RGB-D/MoveIt path
    # remains valid while an independent /api/status HTTP poll times out.
    # No additional camera HTTP request belongs in the servo command path.
    def http_probe_is_not_a_motion_gate():
        raise AssertionError('camera HTTP probe was incorrectly called')
    rig.tabletop_view_ready = http_probe_is_not_a_motion_gate
    policy.hover(plan)
    assert rig.targets
    assert rig.events[-1] == 'TABLETOP_NO_CONTACT_HOVER_HELD'
    assert 'SDK_WAYPOINT_ARRIVAL_VERIFIED' in rig.events


def test_explicit_sdk_readiness_predicate_still_blocks_motion():
    from piper_l_task.bench_calibration_wrist import CalibrationObservationUnavailable
    from piper_l_task.sdk_checked_waypoints import follow
    rig, policy, plan = prepared()
    # This is a caller-supplied separate precondition, NOT the implicit
    # asynchronous camera health probe. No target may be sent on failure.
    snapshot = rig.read('explicit_readiness')
    with pytest.raises(CalibrationObservationUnavailable, match='explicit SDK'):
        follow(policy, plan['start_joints_rad'], plan['command_joints_rad'],
               snapshot, readiness=lambda: False)
    assert rig.targets == []


def test_sdk_waypoints_reject_stuck_encoder():
    rig, policy, plan = prepared()
    rig.no_motion = True
    with pytest.raises(TrackingDeviation, match='encoder has no progress'):
        policy.hover(plan)
    assert rig.targets
    assert len(rig.targets) < 25


def test_recorded_carry_zero_axis_cannot_block_remaining_axis_progress():
    from types import SimpleNamespace
    from piper_l_task.sdk_checked_waypoints import (
        pacing_error, settled_zero_axes, terminal_zero_tail,
    )
    from piper_l_task.near_zero_feedback import NearZeroReference

    radians = lambda angles: tuple(map(math.radians, angles))
    anchor = SimpleNamespace(
        joints=radians((-102.506, 98.382, -36.210, -11.407, 34.827, -45.472)),
        motors=radians((-102.445, 97.231, -36.555, -11.402, 34.779, -45.493)),
    )
    stopped = SimpleNamespace(
        joints=radians((-.948, .932, -.384, 0., 0., -.379)),
        motors=radians((-.859, 1.547, -.802, -.057, -.172, -.344)),
    )
    last = radians((-.870, .865, -.326, -.061, .288, -.389))
    next_goal = radians((-.864, .86, -.325, -.060, .286, -.386))
    goal = (0.,) * 6
    reference = NearZeroReference(anchor)
    estimated = reference.estimate(stopped)
    error = reference.endpoint_errors(stopped, last)
    assert max(error) > math.radians(.25)
    tail = terminal_zero_tail([last, next_goal, goal], goal)
    axes = settled_zero_axes(stopped, estimated, 1, tail)
    assert 4 in axes
    assert pacing_error(error, axes) < math.radians(.15)
    assert pacing_error((abs(a-b) for a,b in zip(estimated,next_goal)),axes) < math.radians(.25)
    assert not arrival_evidence(stopped, goal, estimated)

    excursion = radians((0.,0.,0.,0.,.51,0.))
    tail = terminal_zero_tail([last, next_goal, excursion, goal], goal)
    assert 4 not in settled_zero_axes(stopped, estimated, 1, tail)
    assert pacing_error(radians((.30,0.,0.,0.,.30,0.)), (4,)) == pytest.approx(math.radians(.30))
    assert pacing_error(radians((0.,0.,0.,0.,.51,0.)), (4,)) == pytest.approx(math.radians(.51))


def test_sdk_waypoints_reject_mode_change_before_more_targets():
    rig, policy, plan = prepared()
    orig = policy.read
    def read(phase):
        s = orig(phase)
        return replace(s, motion_mode=0) if phase=='sdk_checked_waypoints' and rig.targets else s
    policy.read = read
    with pytest.raises(TrackingDeviation, match='control/enable fault'):
        policy.hover(plan)
    assert len(rig.targets) == 1


def test_sdk_waypoints_reject_uncommanded_joint_path_escape():
    rig, policy, plan = prepared()
    orig = policy.read
    def read(phase):
        s = orig(phase)
        if phase == 'sdk_checked_waypoints' and rig.targets:
            q = list(s.joints)
            q[3] += math.radians(1)
            return replace(s,joints=tuple(q))
        return s
    policy.read = read
    with pytest.raises(TrackingDeviation, match='left reviewed joint path'):
        policy.hover(plan)
    assert len(rig.targets) == 1


def test_arrival_requires_controller_and_encoder_target_agreement():
    rig, _, plan = prepared()
    s=rig.read('test')
    goal=list(s.joints);goal[1]+=math.radians(1)
    assert not arrival_evidence(s,goal,s.joints)
    assert arrival_evidence(s,s.joints,s.joints)
    # A close SDK joint report with a bad inferred pose does not count.
    off = list(s.joints);off[1] += math.radians(.5)
    assert not arrival_evidence(s,s.joints,off)


def test_task_progress_tail_is_incremental_and_preserves_partial_lines(tmp_path):
    p=tmp_path/'task.log'
    p.write_text('old task\n')
    reader=AppendedLines(p,skip_existing=True)
    with p.open('ab') as f:f.write('[步骤01] 采'.encode())
    assert reader.drain()==[]
    with p.open('ab') as f:f.write('集\n[完成] 执行\n'.encode())
    assert reader.drain()==['[步骤01] 采集','[完成] 执行']
    assert reader.drain()==[]
    assert progress_line('原因：运动停止')
    assert not progress_line('{"phase":"command","api":"move_j"}')


def test_task_progress_tail_handles_truncated_log(tmp_path):
    p=tmp_path/'task.log';p.write_text('a'*100+'\n')
    reader=AppendedLines(p,skip_existing=True)
    p.write_text('[任务停止] test\n')
    assert reader.drain()==['[任务停止] test']


def test_camera_http_monitor_is_not_polled_during_reviewed_sdk_no_contact_motion():
    rig, policy, plan = prepared()
    calls = []
    def camera_ready():
        calls.append(1)
        return len(calls) == 1
    rig.tabletop_view_ready = camera_ready
    policy.hover(plan)
    assert len(calls) == 0
    assert 'SDK_WAYPOINT_ARRIVAL_VERIFIED' in rig.events


def test_qualification_samples_remain_available_without_extra_motion_commands():
    rig, policy, plan = prepared()
    policy.hover(plan)
    assert rig.events.count('trajectory_stream_feedback') >= 20


def test_realistic_controller_motor_offset_does_not_fake_endpoint_timeout():
    """PiPER logs can show ~0.8deg accumulated joint/motor position difference."""
    rig,policy,plan=prepared()
    original=policy.read
    q0=rig.q[1]
    def lagging_motor(phase):
        s=original(phase)
        travel=max(0.,s.joints[1]-q0)
        offset=min(math.radians(.8),.4*travel)
        motors=list(s.motors)
        motors[1]-=offset
        return replace(s,motors=tuple(motors))
    policy.read=lagging_motor
    policy.hover(plan)
    assert 'SDK_WAYPOINT_ARRIVAL_VERIFIED' in rig.events


def test_sdk_waypoints_rejects_frozen_motor_if_joint_reports_motion():
    rig,policy,plan=prepared()
    original=policy.read
    m0=rig.m[1]
    def stuck_motor(phase):
        s=original(phase)
        if phase=='sdk_checked_waypoints':
            motors=list(s.motors);motors[1]=m0
            return replace(s,motors=tuple(motors))
        return s
    policy.read=stuck_motor
    with pytest.raises(TrackingDeviation,match='motor frozen'):
        policy.hover(plan)


def test_endpoint_stationarity_handles_real_piper_quantization_without_ignoring_motor():
    """A logged stationary J5/J6 is noisy by 1-2 motor ticks, not 0.05deg."""
    from piper_l_task.sdk_checked_waypoints import endpoint_still_within_window
    rig, _, _ = prepared()
    reference = rig.read('test')
    anchor = tuple(reference.joints) + tuple(reference.motors)
    # Real data: controller J3 might vary by 0.09deg, and stationary motor
    # readings on J5/J6 can jump 0.1146deg (two 0.001rad ticks).
    joints = list(reference.joints)
    joints[2] += math.radians(.09)
    motors = list(reference.motors)
    motors[4] += .002
    motors[5] -= .002
    assert endpoint_still_within_window(
        replace(reference, joints=tuple(joints), motors=tuple(motors)), anchor)
    assert not endpoint_still_within_window(
        replace(reference, motors=tuple(motors[:4] + [motors[4] + .003, motors[5]])),
        anchor)


def test_endpoint_stationarity_rejects_controller_joint_drift():
    from piper_l_task.sdk_checked_waypoints import endpoint_still_within_window
    rig, _, _ = prepared()
    snap = rig.read('test')
    anchor = tuple(snap.joints) + tuple(snap.motors)
    joints = list(snap.joints)
    joints[0] += math.radians(.13)
    assert not endpoint_still_within_window(replace(snap, joints=tuple(joints)), anchor)


def test_sdk_waypoints_realistic_quantized_endpoint_reaches_verified_hold():
    """Replay adversarial endpoint jitter; old <=0.05deg gate timed out."""
    rig, policy, plan = prepared()
    original = policy.read
    goal = plan['goal_joints_rad']
    counter = [0]

    def quantized_read(phase):
        s = original(phase)
        if (phase == 'sdk_checked_waypoints' and rig.targets
                and all(abs(a-b) < 1e-10 for a,b in zip(rig.targets[-1], goal))):
            n = counter[0]
            counter[0] += 1
            joints = list(s.joints)
            motors = list(s.motors)
            velocities = list(s.velocities)
            # 0.09deg controller jitter and persistent 0.001/0.002rad
            # motor-position quantization on the wrist joints.
            joints[2] += math.radians(.09) if n % 5 == 0 else 0.
            motors[4] += (0., .001, .002)[n % 3]
            motors[5] -= (0., .001, .002)[(n + 1) % 3]
            # Contradictory raw velocity spikes are *not* an excuse to
            # disregard actual position drift, but neither certify motion.
            velocities[4] = math.radians(26.76 if n % 2 else -21.26)
            velocities[5] = math.radians(21.26 if n % 2 else -17.0)
            return replace(s, joints=tuple(joints), motors=tuple(motors),
                           velocities=tuple(velocities))
        return s

    policy.read = quantized_read
    policy.hover(plan)
    assert counter[0] >= 15  # sufficient fresh feedback samples for dwell
    assert 'SDK_WAYPOINT_ARRIVAL_VERIFIED' in rig.events
    assert rig.events[-1] == 'TABLETOP_NO_CONTACT_HOVER_HELD'


def test_endpoint_stationarity_rejects_actual_motor_drift_beyond_window():
    from piper_l_task.sdk_checked_waypoints import endpoint_still_within_window
    rig, _, _ = prepared()
    snap = rig.read('test')
    anchor = tuple(snap.joints) + tuple(snap.motors)
    motors = list(snap.motors)
    motors[5] += math.radians(.20)
    assert not endpoint_still_within_window(replace(snap,motors=tuple(motors)),anchor)


def test_sdk_hover_hold_quantized_raw_speed_spikes_not_false_stopped():
    """SDK hold corroborates actual position, not false raw-speed spikes."""
    rig, policy, plan = prepared()
    original = policy.read
    count = [0]
    def still_with_noisy_speed(phase):
        s = original(phase)
        if phase == 'hover_hold':
            n = count[0]
            count[0] += 1
            motors = list(s.motors)
            motors[4] += (0., .001, .002)[n % 3]
            motors[5] += (0., .001, .002)[(n+1) % 3]
            raw = list(s.velocities)
            raw[4] = math.radians(26.76 if n%2 else -21.26)
            raw[5] = math.radians(21.26 if n%2 else -17.0)
            return replace(s,motors=tuple(motors),velocities=tuple(raw))
        return s
    policy.read = still_with_noisy_speed
    policy.hover(plan)
    assert count[0] > 20
    assert rig.events[-1] == 'TABLETOP_NO_CONTACT_HOVER_HELD'


def test_sdk_hover_hold_still_rejects_gross_raw_speed():
    from piper_l_task.bench_failure import ReportedSpeedLimitExceeded
    rig, policy, plan = prepared()
    original = policy.read
    def gross_speed(phase):
        s = original(phase)
        if phase=='hover_hold':
            velocities=list(s.velocities)
            velocities[4]=math.radians(70.)
            return replace(s, velocities=tuple(velocities))
        return s
    policy.read = gross_speed
    with pytest.raises(ReportedSpeedLimitExceeded, match='hard raw velocity ceiling'):
        policy.hover(plan)
