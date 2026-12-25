import math
from dataclasses import replace
from types import SimpleNamespace

import pytest

from piper_l_task.lifecycle import Snapshot
from piper_l_task.feedback import (
    FeedbackStore, SOURCE_IDS, decode,
)
from piper_l_task.bench_failure import TrackingDeviation
from piper_l_task.sdk_native_carry import NativeCarryCompletion


GOAL = (0.,)*6


def snap(t, status, qdeg=0., **kwargs):
    q = (math.radians(qdeg), 0., 0., 0., 0., 0.)

    s = Snapshot(
        (t,)*16, q, q, GOAL, (True,)*6,
        ctrl_mode=1,
        motion_mode=1,
        motion_status=status,
    )

    return replace(s, **kwargs)


def observer():
    return NativeCarryCompletion(GOAL, submitted_at=10.)


@pytest.mark.parametrize("status", [0, 1])
def test_decode_official_status_into_snapshot(status):
    assert tuple(SOURCE_IDS[:4]) == (
        0x2A1, 0x2A5, 0x2A6, 0x2A7
    )

    samples = {}

    for cid in SOURCE_IDS:
        if cid == 0x2A1:
            values = decode(
                cid, bytes((1,0,1,0,status,0,0,0))
            )
        elif cid in (0x2A5, 0x2A6, 0x2A7):
            values = (0.,0.)
        elif 0x251 <= cid <= 0x256:
            values = (0.,0.,0.)
        elif 0x261 <= cid <= 0x266:
            values = (24.,20.,20.,0x40,0.)
        else:
            raise AssertionError(cid)

        samples[cid] = SimpleNamespace(
            values=values, timestamp=11.
        )

    health = dict(
        fault=None,
        missing=[],
        stale=[],
        motor_interval_max_s=(.01,)*6,
    )

    store = SimpleNamespace(
        view=lambda now: (samples, health)
    )

    s = FeedbackStore.snapshot(store)

    assert s.motion_status == status
    assert s.arm_status == 0
    assert all(s.enabled)


def test_old_snapshot_does_not_complete():
    c = observer()
    assert not c.observe(snap(9.9, 0))


def test_fresh_done_without_busy_is_not_completion():
    c = observer()
    assert not c.observe(snap(10.1, 0))


def test_official_busy_then_done():
    c = observer()
    assert not c.observe(snap(10.1, 1, 30.))
    assert not c.observe(snap(11., 1, 1.))
    assert c.observe(snap(12., 0))


def test_repeated_status_not_new_evidence():
    c = observer()
    assert not c.observe(snap(10.1, 1, 30.))
    assert not c.observe(snap(10.1, 0))


def test_done_but_measured_position_wrong():
    c = observer()
    assert not c.observe(snap(10.1, 1, 30.))
    assert not c.observe(snap(11., 0, 1.))


def test_position_correct_but_sdk_still_busy():
    c = observer()
    assert not c.observe(snap(10.1, 1))


def test_old_joint_frames_cannot_complete():
    c = observer()
    assert not c.observe(snap(10.1, 1, 30.))

    times = (11.,) + (10.,)*3 + (11.,)*12

    assert not c.observe(
        snap(11., 0, source_times=times)
    )


@pytest.mark.parametrize("kwargs", [
    {"arm_status": 4},
    {"driver_fault": True},
    {"joint_fault": True},
    {"ctrl_mode": 0},
    {"motion_mode": 2},
    {"teach_status": 1},
    {"enabled": (True,True,False,True,True,True)},
])
def test_official_done_does_not_override_faults(kwargs):
    c = observer()

    with pytest.raises(TrackingDeviation):
        c.observe(snap(11., 0, **kwargs))


def test_unknown_motion_status_not_accepted():
    c = observer()

    with pytest.raises(TrackingDeviation):
        c.observe(snap(11., -1))


def test_no_motor_based_near_zero_override():
    c = observer()
    assert not c.observe(snap(10.1, 1, 30.))

    s = snap(11., 0, .3, motors=GOAL)

    assert not c.observe(s)


def test_nonzero_goal_outside_candidate_scope():
    with pytest.raises(ValueError):
        NativeCarryCompletion(
            (0.1,0.,0.,0.,0.,0.), 10.
        )
