import math
from types import SimpleNamespace

from piper_l_task.sdk_checked_waypoints import (
    settled_zero_axes, terminal_zero_tail,
    pacing_error, arrival_evidence,
)


def rad(values):
    return tuple(map(math.radians, values))


RAW = rad([0.603, 0.662, -0.312, 0, 0, 0.616])
ESTIMATE = rad([
    0.603, 0.662, -0.312,
    0.1292385852105944,
    -0.15569337619974963,
    0.616,
])
LAST = rad([
    0.5512269836674313,
    0.6247182514297913,
    -0.3094118537465322,
    0.10121705550379442,
    0.2465925168625458,
    0.5950373238165885,
])
GOAL = (0.0,) * 6


def test_recorded_j5_zero_tail():
    snapshot = SimpleNamespace(joints=RAW)
    tail = terminal_zero_tail([LAST, GOAL], GOAL)
    axes = settled_zero_axes(snapshot, ESTIMATE, 1, tail)
    assert axes == (3, 4)
    errors = tuple(abs(a-b) for a,b in zip(ESTIMATE, LAST))
    assert pacing_error(errors, axes) <= math.radians(.15)


def test_nonzero_controller_not_exempted():
    raw = list(RAW)
    raw[4] = math.radians(.001)
    s = SimpleNamespace(joints=raw)
    assert 4 not in settled_zero_axes(s, ESTIMATE, 1, [0]*6)


def test_larger_inferred_error_not_exempted():
    q = list(ESTIMATE)
    q[4] = math.radians(-.21)
    s = SimpleNamespace(joints=RAW)
    assert 4 not in settled_zero_axes(s, q, 1, [0]*6)


def test_future_excursion_not_exempted():
    excursion = list(GOAL)
    excursion[4] = math.radians(.6)
    tail = terminal_zero_tail([LAST, excursion, GOAL], GOAL)
    s = SimpleNamespace(joints=RAW)
    assert 4 not in settled_zero_axes(s, ESTIMATE, 1, tail)


def test_nonzero_goal_not_exempted():
    goal = list(GOAL)
    goal[4] = math.radians(.1)
    tail = terminal_zero_tail([LAST, goal], goal)
    s = SimpleNamespace(joints=RAW)
    assert 4 not in settled_zero_axes(s, ESTIMATE, 1, tail)


def test_path_tube_error_not_ignored():
    errors = [0.0]*6
    errors[4] = math.radians(.51)
    assert pacing_error(errors, (4,)) > math.radians(.25)


def test_recorded_pose_not_final_arrival():
    s = SimpleNamespace(joints=RAW)
    assert not arrival_evidence(s, GOAL, ESTIMATE)
