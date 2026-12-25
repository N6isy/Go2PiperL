from __future__ import annotations

import numpy as np
import pytest
from dataclasses import replace
from pathlib import Path

from basket_alignment_policy import BasketAlignmentDecision
from basket_reverse_recovery import BasketReverseConfig, BasketReverseRecovery, parking_arrival_valid
from basket_rgbd_detector import BasketObservation


HELD = BasketAlignmentDecision("hold", 0.0, 0.0, 0, False, "cropped edge")
ALIGNED = BasketAlignmentDecision("aligned", 0.0, 0.0, 3, True, "arrived", 0.34, 0.0)
TOO_CLOSE_TO_TURN = BasketAlignmentDecision(
    "turn", 0.0, -0.08, 3, False, "close but off-axis", 0.34, 12.0
)


def _close_edge():
    return BasketObservation(
        bbox_xyxy=(450, 203, 640, 480),
        center_pixel=(545, 340),
        mask_pixels=20000,
        area_fraction=0.08,
        depth_m=0.373,
        near_depth_m=0.338,
        safety_depth_m=0.330,
        depth_spread_m=0.05,
        depth_pixels=3000,
        bearing_deg=20.4,
        position_camera_m=(0.1, 0.0, 0.373),
        confidence=0.9,
        clipped=True,
        mask=np.ones((480, 640), dtype=bool),
    )


def test_close_unusable_basket_edge_reverses_once_then_reacquires() -> None:
    recovery = BasketReverseRecovery()
    edge = _close_edge()
    for index in range(3):
        assert recovery.update(edge, HELD, (0.0, 0.0), 0.0, 1.0, float(index)) is None
    decision = recovery.update(edge, HELD, (0.0, 0.0), 0.0, 1.0, 3.0)
    assert decision.state == "reverse_reacquire"
    assert decision.forward_mps == -0.04
    assert recovery.update(edge, HELD, (-0.10, 0.0), 0.0, 0.9, 5.0).state == "reverse_reacquire"
    finished = recovery.update(edge, HELD, (-0.151, 0.0), 0.0, 0.8, 6.0)
    assert finished.state == "hold"
    assert recovery.completed
    assert recovery.update(edge, HELD, (-0.151, 0.0), 0.0, 0.8, 7.0) is None


def test_missing_depth_can_trigger_only_one_bounded_reverse() -> None:
    recovery = BasketReverseRecovery()
    for index in range(7):
        assert recovery.update(None, HELD, (0.0, 0.0), 0.0, 1.0, float(index)) is None
    assert recovery.update(None, HELD, (0.0, 0.0), 0.0, 1.0, 7.0).state == "reverse_reacquire"


def test_no_rear_scan_fails_closed() -> None:
    recovery = BasketReverseRecovery()
    for index in range(4):
        decision = recovery.update(_close_edge(), HELD, (0.0, 0.0), 0.0, None, float(index))
    assert decision.state == "hold"
    assert recovery.failure is not None


def test_close_off_axis_full_basket_backs_up_before_turning() -> None:
    recovery = BasketReverseRecovery()
    full = _close_edge()
    full = BasketObservation(
        bbox_xyxy=(100, 20, 540, 450),
        center_pixel=full.center_pixel,
        mask_pixels=full.mask_pixels,
        area_fraction=full.area_fraction,
        depth_m=full.depth_m,
        near_depth_m=full.near_depth_m,
        safety_depth_m=full.safety_depth_m,
        depth_spread_m=full.depth_spread_m,
        depth_pixels=full.depth_pixels,
        bearing_deg=12.0,
        position_camera_m=full.position_camera_m,
        confidence=full.confidence,
        clipped=False,
        mask=full.mask,
    )
    for index in range(3):
        assert recovery.update(full, TOO_CLOSE_TO_TURN, (0.0, 0.0), 0.0, 1.0, float(index)) is None
    assert recovery.update(full, TOO_CLOSE_TO_TURN, (0.0, 0.0), 0.0, 1.0, 3.0).state == "reverse_reacquire"


def test_blocked_rear_corridor_fails_closed() -> None:
    recovery = BasketReverseRecovery()
    for index in range(4):
        decision = recovery.update(_close_edge(), HELD, (0.0, 0.0), 0.0, 0.40, float(index))
    assert decision.forward_mps == 0.0
    assert "rear corridor" in recovery.failure


def test_recovery_does_not_override_valid_arrival() -> None:
    recovery = BasketReverseRecovery()
    for index in range(10):
        assert recovery.update(_close_edge(), ALIGNED, (0.0, 0.0), 0.0, 1.0, float(index)) is None
    assert not recovery.active


def test_rear_clearance_loss_and_sideways_drift_stop_reverse() -> None:
    recovery = BasketReverseRecovery()
    for index in range(4):
        recovery.update(_close_edge(), HELD, (0.0, 0.0), 0.0, 1.0, float(index))
    stopped = recovery.update(_close_edge(), HELD, (-0.04, 0.07), 0.0, 1.0, 4.0)
    assert stopped.forward_mps == 0.0
    assert recovery.failure is not None


def parking_recovery():
    return BasketReverseRecovery(BasketReverseConfig(
        minimum_arrival_depth_m=.28, restore_depth_m=.30))


def parking_cue(depth=.237, *, partial=True):
    return replace(_close_edge(), near_depth_m=depth, safety_depth_m=depth-.02,
                   bbox_xyxy=(0, 0, 478, 440) if partial else (100, 20, 540, 450),
                   bearing_deg=-11.9, clipped=partial)


@pytest.mark.parametrize('partial', [False, True])
def test_recorded_0237_meter_arrival_must_retreat_before_success(partial):
    recovery = parking_recovery()
    cue = parking_cue(partial=partial)
    for now in (0., .4):
        decision = recovery.update(cue, ALIGNED, (0., 0.), 0., 1., now)
        assert not decision.aligned and decision.forward_mps == 0.
    decision = recovery.update(cue, ALIGNED, (0., 0.), 0., 1., .8)
    assert recovery.stand_off and recovery.active
    assert not decision.aligned and decision.forward_mps == -.04
    assert decision.yaw_rate_rps == 0.
    for now,depth in [(2.,.30),(2.4,.31),(2.8,.30)]:
        decision = recovery.update(parking_cue(depth,partial=partial), ALIGNED,
                                   (-.065,0.), 0., .9, now)
        assert not decision.aligned
        assert decision.forward_mps == decision.yaw_rate_rps == 0.
    assert recovery.completed and not recovery.active
    assert recovery.update(parking_cue(.30,partial=partial), ALIGNED,
                           (-.065,0.),0.,.9,3.) is None


@pytest.mark.parametrize('rear', [None, .40])
def test_too_close_with_unavailable_or_blocked_rear_cannot_claim_arrival(rear):
    recovery = parking_recovery()
    for now in (0., .4, .8):
        decision = recovery.update(parking_cue(), ALIGNED, (0.,0.),0.,rear,now)
        assert not decision.aligned and decision.forward_mps == 0.
    assert recovery.failure


def test_parking_retreat_pauses_on_missing_target_and_never_accepts_inner_wall_jump():
    recovery = parking_recovery()
    for now in (0.,.4,.8):
        recovery.update(parking_cue(), ALIGNED,(0.,0.),0.,1.,now)
    decision = recovery.update(None,ALIGNED,(-.03,0.),0.,1.,1.2)
    assert decision.forward_mps == 0 and not decision.aligned
    # A depth jump must not falsely certify restored spacing.
    decision = recovery.update(parking_cue(.55),ALIGNED,(-.03,0.),0.,1.,1.6)
    assert not decision.aligned and decision.forward_mps == 0.
    assert 'depth jumped' in recovery.failure


def test_reverse_budget_cannot_be_repeated_to_fix_another_too_close_arrival():
    recovery = parking_recovery()
    for now in (0.,.4,.8):
        recovery.update(parking_cue(),ALIGNED,(0.,0.),0.,1.,now)
    for now in (1.2,1.6,2.):
        recovery.update(parking_cue(.30),ALIGNED,(-.065,0.),0.,1.,now)
    assert recovery.completed
    decision = recovery.update(parking_cue(),ALIGNED,(-.065,0.),0.,1.,2.4)
    assert decision.forward_mps == 0 and not decision.aligned
    assert 'budget was used' in recovery.failure


@pytest.mark.parametrize('xy,yaw,now,rear', [((-.151,0.),0.,2.,1.),
    ((-.05,.07),0.,2.,1.), ((-.04,0.),.2,2.,1.), ((-.04,0.),0.,8.,1.),
    ((-.04,0.),0.,2.,None)])
def test_stand_off_keeps_distance_drift_timeout_and_feedback_guards(xy,yaw,now,rear):
    recovery = parking_recovery()
    for time in (0.,.4,.8):
        recovery.update(parking_cue(),ALIGNED,(0.,0.),0.,1.,time)
    decision = recovery.update(parking_cue(.25),ALIGNED,xy,yaw,rear,now)
    assert recovery.failure and not decision.aligned
    assert decision.forward_mps == decision.yaw_rate_rps == 0.


def test_runner_resets_old_success_and_depth_latches_after_retreat():
    source = (Path(__file__).resolve().parents[1]/'autonomous_basket_docking.py').read_text()
    assert 'minimum_arrival_depth_m=args.stop_depth - .02' in source
    assert 'restore_depth_m=args.stop_depth' in source
    assert 'reverse_recovery.failure is None' in source
    assert 'reverse_completed_before = reverse_recovery.completed' in source
    assert 'not reverse_completed_before\n' in source
    block = source[source.index('reverse_recovery.completed\n'):source.index('dispatch(decision)',
                source.index('reverse_recovery.completed\n'))]
    assert 'policy.reset()' in block
    assert 'MapStagingEdgeReacquirer(' in block
    assert 'if reverse_recovery.failure:' in block
    assert "'blocked', 0., 0., 0, False, reverse_recovery.failure" in block


@pytest.mark.parametrize('depth', [.28,.29,.30])
def test_parking_band_does_not_retreat_an_acceptable_arrival(depth):
    recovery = parking_recovery()
    for now in (0.,.4,.8):
        assert recovery.update(parking_cue(depth),ALIGNED,(0.,0.),0.,1.,now) is None
    assert not recovery.active


def test_stand_off_only_mode_does_not_enable_blind_missing_target_reverse():
    recovery = BasketReverseRecovery(BasketReverseConfig(
        minimum_arrival_depth_m=.28, restore_depth_m=.30, allow_view_recovery=False))
    for now in range(12):
        assert recovery.update(None,HELD,(0.,0.),0.,1.,float(now)) is None
    assert not recovery.active


def test_small_unverified_patch_cannot_authorize_parking_retreat():
    recovery = parking_recovery()
    cue = replace(parking_cue(),bbox_xyxy=(580,0,640,180))
    decision = recovery.update(cue,ALIGNED,(0.,0.),0.,1.,0.)
    assert recovery.failure and not decision.aligned
    assert decision.forward_mps == decision.yaw_rate_rps == 0.

    recovery = BasketReverseRecovery()
    for index in range(4):
        recovery.update(_close_edge(), HELD, (0.0, 0.0), 0.0, 1.0, float(index))
    stopped = recovery.update(_close_edge(), HELD, (-0.04, 0.0), 0.0, None, 4.0)
    assert stopped.forward_mps == 0.0
    assert recovery.failure is not None


def test_recorded_depth_rebound_cannot_erase_pending_retreat_or_claim_success():
    recovery = parking_recovery()
    readings = (.261,.277,.290)
    for i,depth in enumerate(readings):
        normal = replace(ALIGNED,control_depth_m=.261)
        result = recovery.update(parking_cue(depth),normal,(0.,0.),0.,1.,i*.4)
        assert not result.aligned
    assert recovery.active and recovery.stand_off_required
    assert result.forward_mps == -.04
    assert recovery.stand_off_reference_depth_m == .261
    assert recovery.required_retreat_m == pytest.approx(.039)
    # Sensor rebound with zero movement must not end the reverse.
    for now in (1.2,1.6,2.):
        result = recovery.update(parking_cue(.32),normal,(0.,0.),0.,1.,now)
        assert result.forward_mps == -.04 and not recovery.completed
    # Nor is 2 cm enough to restore the remembered 0.261 m front edge.
    result = recovery.update(parking_cue(.33),normal,(-.02,0.),0.,1.,2.4)
    assert result.forward_mps == -.04 and not recovery.completed
    for now in (2.8,3.2,3.6):
        result = recovery.update(parking_cue(.33),normal,(-.04,0.),0.,1.,now)
        assert not result.aligned and result.forward_mps == 0.
    assert recovery.completed and not recovery.stand_off_required


def test_after_retreat_old_front_reference_cannot_be_erased_by_inner_wall_approach():
    recovery = parking_recovery()
    normal = replace(ALIGNED,control_depth_m=.261)
    for i in range(3):
        recovery.update(parking_cue(.29),normal,(0.,0.),0.,1.,i*.4)
    for now in (1.2,1.6,2.):
        recovery.update(parking_cue(.33),normal,(-.04,0.),0.,1.,now)
    assert recovery.completed
    assert recovery.reference_depth_estimate((-.04,0.)) == pytest.approx(.301)
    normal = replace(ALIGNED,control_depth_m=.30)
    # Resumed forward approach cannot accept a far surface after undoing the
    # physical recovery. The estimate is a STOP guard, not raw camera depth.
    result = recovery.update(parking_cue(.30),normal,(-.01,0.),0.,1.,2.4)
    assert recovery.reference_depth_estimate((-.01,0.)) == pytest.approx(.271)
    assert recovery.failure and not result.aligned and result.forward_mps == 0.


@pytest.mark.parametrize('raw,controlled,expected', [(.29,.261,False),(.277,.29,False),
    (.29,.29,True),(.33,.29,True),(.30,.31,False),(.30,None,False),
    (.30,float('nan'),False),(float('nan'),.29,False)])
def test_final_arrival_gate_checks_raw_lower_bound_and_tracked_parking_band(raw,controlled,expected):
    normal = replace(ALIGNED,control_depth_m=controlled)
    assert parking_arrival_valid(parking_cue(raw),normal,.28,.30) is expected


def test_runner_arrival_gate_precedes_dispatch_and_success():
    source = (Path(__file__).resolve().parents[1]/'autonomous_basket_docking.py').read_text()
    gate = source.index('if decision.aligned and not parking_arrival_valid(')
    assert gate < source.index('dispatch(decision)',gate)
    assert gate < source.index('if decision.aligned:',gate)


def test_completed_retreat_cannot_claim_arrival_without_reference_pose_feedback():
    recovery = parking_recovery()
    for i in range(3):
        recovery.update(parking_cue(),ALIGNED,(0.,0.),0.,1.,i*.4)
    for now in (1.2,1.6,2.):
        recovery.update(parking_cue(.30),ALIGNED,(-.065,0.),0.,1.,now)
    assert recovery.completed
    result = recovery.update(parking_cue(.30),ALIGNED,None,0.,1.,2.4)
    assert recovery.failure and not result.aligned and result.forward_mps == 0.
