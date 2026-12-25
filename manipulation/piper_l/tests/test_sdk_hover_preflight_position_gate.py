"""SDK-only no-contact hover preflight, synthetic CAN; no robot transport."""
from dataclasses import replace
import math

import pytest

from test_tabletop_hover import fixture


def rig_sdk_five_percent():
    rig, policy, plan = fixture()
    policy.speed_percent = 5
    policy.use_sdk_checked_waypoints = True
    rig.set_speed_percent = lambda n: None if n == 5 else (_ for _ in ()).throw(AssertionError(n))
    plan['execution_mode'] = 'timed_stream'
    plan['speed_percent'] = 5
    return rig, policy, plan


def test_real_j5_raw_speed_spikes_with_two_encoder_bins_do_not_block_sdk_preflight():
    """Actual scenario: 19-27deg/s speed reports but stationary encoder data."""
    rig, policy, plan = rig_sdk_five_percent()
    original = policy.read

    def readings(phase):
        s = original(phase)
        if phase in ('hover_preflight', 'hover_configure'):
            velocities = list(s.velocities)
            velocities[4] = math.radians(19.2 if int(rig.t * 50) % 3 == 0 else 26.6)
            motors = list(s.motors)
            motors[4] += .002 if int(rig.t * 50) % 2 else 0.0
            return replace(s, motors=tuple(motors), velocities=tuple(velocities))
        return s

    policy.read = readings
    policy.hover(plan)
    assert rig.targets
    assert 'SDK_HOVER_STATIONARY_ENTRY_VERIFIED' in rig.events
    assert rig.events.count('SDK_HOVER_STATIONARY_ENTRY_VERIFIED') == 2
    assert 'SDK_WAYPOINT_ARRIVAL_VERIFIED' in rig.events
    assert 'SPEED_SAMPLE_PENDING' not in rig.events


def test_sdk_preflight_rejects_actual_controller_drift_without_command():
    rig, policy, plan = rig_sdk_five_percent()
    original = policy.read

    def drift(phase):
        s = original(phase)
        if phase == 'hover_preflight' and rig.t >= 10.12:
            q = list(s.joints)
            q[4] += math.radians(.24)
            return replace(s, joints=tuple(q))
        return s

    policy.read = drift
    with pytest.raises((ValueError, RuntimeError), match='hover start|position drift'):
        policy.hover(plan)
    assert not rig.targets


def test_sdk_preflight_rejects_motor_drift_without_motion_command():
    rig, policy, plan = rig_sdk_five_percent()
    original = policy.read

    def drift(phase):
        s = original(phase)
        if phase == 'hover_preflight' and rig.t >= 10.12:
            m = list(s.motors)
            m[4] += math.radians(.26)
            return replace(s, motors=tuple(m))
        return s

    policy.read = drift
    with pytest.raises((ValueError, RuntimeError), match='motor moved|position drift'):
        policy.hover(plan)
    assert not rig.targets


def test_sdk_preflight_refuses_disabled_axis_without_motion_command():
    rig, policy, plan = rig_sdk_five_percent()
    original = policy.read

    def disabled(phase):
        s = original(phase)
        if phase == 'hover_preflight':
            return replace(s, enabled=(True,) * 5 + (False,))
        return s

    policy.read = disabled
    with pytest.raises(RuntimeError, match='six enabled axes'):
        policy.hover(plan)
    assert not rig.targets


def test_sdk_preflight_refuses_stale_can_without_motion_command():
    rig, policy, plan = rig_sdk_five_percent()
    original = policy.read
    old_times = None

    def stale(phase):
        nonlocal old_times
        s = original(phase)
        if phase == 'hover_preflight':
            if old_times is None:
                old_times = s.source_times
            return replace(s, source_times=old_times)
        return s

    policy.read = stale
    with pytest.raises(RuntimeError, match='CAN feedback stale'):
        policy.hover(plan)
    assert not rig.targets


def test_sdk_preflight_refuses_hard_raw_speed_ceiling():
    rig, policy, plan = rig_sdk_five_percent()
    original = policy.read

    def implausible(phase):
        s = original(phase)
        if phase == 'hover_preflight':
            return replace(s, velocities=(math.radians(90),) + (0.,) * 5)
        return s

    policy.read = implausible
    with pytest.raises(RuntimeError, match='hard raw speed ceiling'):
        policy.hover(plan)
    assert not rig.targets


def test_sdk_configure_rejects_actual_drift_before_first_motion_command():
    rig, policy, plan = rig_sdk_five_percent()
    original = policy.read

    def moving_after_configure(phase):
        s = original(phase)
        if phase == 'hover_configure' and rig.t >= 10.75:
            q = list(s.joints)
            q[4] += math.radians(.3)
            return replace(s, joints=tuple(q))
        return s

    policy.read = moving_after_configure
    with pytest.raises(RuntimeError, match='position drift'):
        policy.hover(plan)
    assert not rig.targets


def test_sdk_configure_rejects_lost_motion_mode_before_first_target():
    rig, policy, plan = rig_sdk_five_percent()
    original = policy.read

    def lost_mode(phase):
        s = original(phase)
        if phase == 'hover_configure':
            return replace(s, motion_mode=0)
        return s

    policy.read = lost_mode
    with pytest.raises(TimeoutError, match='hover_configure timeout'):
        policy.hover(plan)
    assert not rig.targets
