"""No ROS, SDK or camera: exercise the actual partial-basket decision path."""
import math

import pytest

from basket_alignment_policy import MapStagingEdgeReacquirer
from tests.test_basket_alignment_policy import observation


def start(yaw=0., xy=(0., 0.), central=True):
    gate = MapStagingEdgeReacquirer(.30, 5.)
    cue = observation(near_depth=.39, safety_depth=.35, bearing=8.,
                      clipped=True, bbox=((150, 0, 640, 440) if central
                                          else (200, 0, 640, 440)))
    for _ in range(3):
        result = gate.update(cue, yaw, xy)
    assert result.state == 'approach_partial'
    return gate, cue


@pytest.mark.parametrize('yaw', [0., math.pi/2, -math.pi/2, math.pi, 2.4])
@pytest.mark.parametrize('central', [True, False])
def test_forward_projection_not_planar_norm(yaw, central):
    gate, cue = start(yaw, (1., 2.), central)
    # Same geometry as the failed run: about 26 cm forward + 27 cm lateral
    # in the feedback, not proof of physical slipping. No discontinuity.
    for i in range(1, 11):
        f, l = .256*i/10, .266*i/10
        xy = (1 + f*math.cos(yaw)-l*math.sin(yaw),
              2 + f*math.sin(yaw)+l*math.cos(yaw))
        result = gate.update(cue, yaw, xy)
    assert result.state == 'approach_partial'
    assert result.forward_mps == .018
    assert gate.forward_progress_m == pytest.approx(.256)
    assert gate.planar_displacement_m == pytest.approx(math.hypot(.256, .266))
    # The displacement metric cannot itself claim arrival.
    assert not result.aligned


def test_true_forward_budget_still_stops():
    gate, cue = start()
    for i in range(1, 10):
        result = gate.update(cue, 0., (.04*i, 0.))
    assert result.state == 'blocked'
    assert 'forward limit' in result.reason
    assert result.forward_mps == result.yaw_rate_rps == 0.


def test_planar_bound_stops_even_when_depth_claims_arrival():
    gate, cue = start()
    for i in range(1, 10):
        assert gate.update(cue, 0., (0., .05*i)).state == 'approach_partial'
    close = observation(near_depth=.299, safety_depth=.25, bearing=8.,
                        clipped=True, bbox=(150, 0, 640, 440))
    result = gate.update(close, 0., (0., .50))
    assert result.state == 'blocked' and not result.aligned
    assert 'planar displacement' in result.reason
    assert gate.update(close, 0., (0., .49)).state == 'blocked'


def test_position_jump_is_latched_across_search_and_full_view():
    gate, cue = start()
    result = gate.update(cue, 0., (.16, 0.))
    assert result.state == 'blocked' and 'jumped' in result.reason
    gate.rearm_after_search()
    full = observation(near_depth=.299, safety_depth=.25)
    assert gate.update(full, 0., (.16, 0.)).state == 'blocked'


@pytest.mark.parametrize('xy,yaw', [((float('nan'), 0.), 0.),
                                    ((0., float('inf')), 0.),
                                    ((0., 0.), float('nan'))])
def test_invalid_pose_cannot_release_a_travel_guard(xy, yaw):
    gate, cue = start()
    result = gate.update(cue, yaw, xy)
    assert result.state == 'blocked' and not result.aligned


def test_backward_feedback_is_not_new_forward_budget():
    gate, cue = start()
    assert gate.update(cue, 0., (-.031, 0.)).state == 'blocked'


def test_rotation_and_search_do_not_change_reference_or_refund_progress():
    gate, cue = start()
    for x in (.10, .20, .30):
        gate.update(cue, 0., (x, 0.))
    gate.rearm_after_search()
    for _ in range(3):
        gate.update(cue, -.2, (.26, 0.))
    assert gate.approach_start_yaw_rad == 0.
    assert gate.forward_progress_m == pytest.approx(.30)
    assert gate.update(cue, -.2, (.36, 0.)).state == 'blocked'


def test_verified_depth_still_controls_arrival():
    gate, cue = start()
    for i in range(1, 9):
        gate.update(cue, 0., (.03*i, .03*i))
    close = observation(near_depth=.299, safety_depth=.25, bearing=8.,
                        clipped=True, bbox=(150, 0, 640, 440))
    result = gate.update(close, 0., (.26, .266))
    assert result.aligned and result.control_depth_m == pytest.approx(.299)
    assert result.forward_mps == result.yaw_rate_rps == 0.


def test_recorded_failed_run_no_longer_hits_a_false_forward_limit():
    # Preserve actual pose/depth/bbox feedback from the stopped 21:34 run.
    # Masks were not logged: use an all-yellow mask for the existing central
    # coverage gate. This tests distance accounting, not detector accuracy.
    import json
    from pathlib import Path
    rows = [json.loads(line) for line in (
        Path(__file__).parent / 'fixtures/basket_partial_20261014_213423.jsonl'
    ).read_text().splitlines()]
    gate = MapStagingEdgeReacquirer(.30, 5.)
    for row in rows:
        cue = observation(near_depth=row['near_depth_m'],
                          safety_depth=row['safety_depth_m'],
                          bearing=row['bearing_deg'], clipped=True,
                          bbox=tuple(row['bbox_xyxy']))
        result = gate.update(cue, row['sport_yaw_rad'], tuple(row['sport_position_xy']))
        assert result is None or result.state != 'blocked'
    assert gate.forward_progress_m < .35
    assert .35 < gate.planar_displacement_m < .50
    assert not result.aligned  # At 0.368 m this is still NOT a completed dock.


def test_live_log_exposes_both_metrics_and_fixed_heading_reference():
    from pathlib import Path
    source = (Path(__file__).resolve().parents[1]
              / 'autonomous_basket_docking.py').read_text()
    for field in ('edge_approach_anchor_yaw_rad', 'edge_forward_progress_m',
                  'edge_planar_displacement_m'):
        assert f'"{field}"' in source
    assert 'PARTIAL APPROACH GUARD:' in source
