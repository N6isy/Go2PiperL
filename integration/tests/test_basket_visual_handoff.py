from types import SimpleNamespace
import numpy as np
import pytest

from basket_visual_handoff import HandoffGate


def observation(depth=0.4, bearing=6.0, confidence=0.9, narrow_side_fragment=False,
                bbox=(20, 10, 620, 460), safety_depth=0.4):
    return SimpleNamespace(
        near_depth_m=depth,
        bearing_deg=bearing,
        confidence=confidence,
        narrow_side_fragment=narrow_side_fragment,
        bbox_xyxy=bbox,
        mask=np.zeros((480, 640), dtype=bool),
        safety_depth_m=safety_depth,
    )


def test_handoff_requires_map_zone_and_three_fresh_consecutive_frames():
    gate = HandoffGate()
    for frame in (1, 2, 3):
        gate.observe(frame, observation(), 10.0 + frame * 0.1)
    assert not gate.ready(0.90, 0.0, 10.3)
    assert not gate.ready(0.70, 0.7, 10.3)
    assert gate.ready(0.70, 0.1, 10.3)
    assert not gate.ready(0.70, 0.1, 11.1)


def test_handoff_rejects_depth_jump_and_bad_frame():
    gate = HandoffGate()
    gate.observe(1, observation(), 1.0)
    gate.observe(2, observation(), 1.1)
    gate.observe(3, observation(depth=2.0), 1.2)
    assert not gate.ready(0.5, 0.0, 1.3)
    gate.observe(3, observation(), 1.25)
    assert gate.streak == 0
    for frame in (4, 5, 6):
        gate.observe(frame, observation(), 1.3 + frame * 0.05)
    assert gate.ready(0.5, 0.0, 1.6)


def test_handoff_rejects_off_axis_or_unverified_color():
    gate = HandoffGate()
    for frame in (1, 2, 3):
        gate.observe(frame, observation(bearing=35.0), float(frame))
    assert not gate.ready(0.5, 0.0, 3.0)
    for frame in (4, 5, 6):
        gate.observe(frame, observation(confidence=0.4), float(frame))
    assert not gate.ready(0.5, 0.0, 6.0)


def test_handoff_accepts_stable_broad_partial_basket_at_map_staging():
    gate = HandoffGate()
    partial = observation(depth=0.415, bearing=17.5,
                          narrow_side_fragment=True, bbox=(374, 0, 640, 277))
    for frame in (1, 2, 3):
        gate.observe(frame, partial, 1.0 + frame * 0.1)
    assert gate.ready(0.5, 0.0, 1.3)
    assert not gate.ready(0.9, 0.0, 1.3)


def test_handoff_rejects_small_or_unstable_partial_yellow_patch():
    gate = HandoffGate()
    small = observation(narrow_side_fragment=True, bearing=18.0,
                        bbox=(580, 0, 640, 180))
    for frame in (1, 2, 3):
        gate.observe(frame, small, 1.0 + frame * 0.1)
    assert not gate.ready(0.5, 0.0, 1.3)
    broad = observation(depth=0.43, narrow_side_fragment=True, bearing=18.0,
                        bbox=(374, 0, 640, 277))
    gate.observe(4, broad, 1.4)
    gate.observe(5, observation(depth=0.31, narrow_side_fragment=True,
                                bearing=18.0, bbox=(374, 0, 640, 277)), 1.5)
    assert not gate.ready(0.5, 0.0, 1.5)


@pytest.mark.parametrize('depth', [0.450001, 0.568, 0.7, 1.5])
def test_far_partial_basket_does_not_authorize_early_nav2_cancellation(depth):
    gate = HandoffGate()
    cue = observation(depth=depth, bearing=17.5, narrow_side_fragment=True,
                      bbox=(374, 0, 640, 277))
    for frame in range(1, 5):
        gate.observe(frame, cue, 1.0 + frame * 0.1)
        assert not gate.ready(0.10, 0.0, 1.0 + frame * 0.1)
    assert gate.streak == 0


@pytest.mark.parametrize('depth', [0.50, 0.62, 0.75])
def test_complete_basket_within_staging_view_authorizes_smooth_handoff(depth):
    gate = HandoffGate()
    cue = observation(depth=depth, bearing=12.0, narrow_side_fragment=False)
    for frame in (1, 2):
        gate.observe(frame, cue, 1.0 + frame * 0.1)
        assert not gate.ready(0.30, 0.0, 1.0 + frame * 0.1)
    gate.observe(3, cue, 1.3)
    assert gate.ready(0.30, 0.0, 1.3)


@pytest.mark.parametrize('depth', [0.7501, 0.95, 1.5])
def test_far_complete_basket_beyond_staging_range_waits_for_nav2(depth):
    gate = HandoffGate()
    cue = observation(depth=depth, bearing=12.0, narrow_side_fragment=False)
    for frame in range(1, 5):
        gate.observe(frame, cue, 1.0 + frame * 0.1)
        assert not gate.ready(0.10, 0.0, 1.0 + frame * 0.1)
    assert gate.streak == 0


@pytest.mark.parametrize('partial', [False, True])
@pytest.mark.parametrize('depth', [0.20, 0.237, 0.30, 0.40, 0.45])
def test_near_depth_boundary_still_requires_three_frames(partial, depth):
    gate = HandoffGate()
    cue = observation(depth=depth, bearing=17.5, narrow_side_fragment=partial,
                      bbox=(374, 0, 640, 277), safety_depth=0.25)
    for frame in (1, 2):
        gate.observe(frame, cue, 1.0 + frame * 0.1)
        assert not gate.ready(0.5, 0.0, 1.0 + frame * 0.1)
    gate.observe(3, cue, 1.3)
    assert gate.ready(0.5, 0.0, 1.3)


@pytest.mark.parametrize('partial', [False, True])
@pytest.mark.parametrize('depth', [0.199, float('nan'), float('inf')])
def test_too_close_or_invalid_depth_does_not_trigger_early_handoff(partial, depth):
    gate = HandoffGate()
    for frame in (1, 2, 3):
        gate.observe(frame, observation(depth=depth, narrow_side_fragment=partial),
                     1.0 + frame * 0.1)
    assert not gate.ready(0.10, 0.0, 1.3)


@pytest.mark.parametrize('partial,inside,outside', [(True, .44, .46), (False, .74, .76)])
def test_crossing_back_above_handoff_depth_requires_reconfirmation(partial, inside, outside):
    gate = HandoffGate()
    def cue(depth):
        return observation(depth=depth, bearing=17.5, narrow_side_fragment=partial,
                           bbox=(374, 0, 640, 277))
    for frame in (1, 2, 3):
        gate.observe(frame, cue(inside), 1.0 + frame * .1)
    assert gate.ready(.5, 0.0, 1.3)
    gate.observe(4, cue(outside), 1.4)
    assert not gate.ready(.5, 0.0, 1.4)
    for frame in (5, 6):
        gate.observe(frame, cue(inside), 1.0 + frame * .1)
        assert not gate.ready(.5, 0.0, 1.0 + frame * .1)
    gate.observe(7, cue(inside), 1.7)
    assert gate.ready(.5, 0.0, 1.7)
