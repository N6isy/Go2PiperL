from types import SimpleNamespace as NS
from unittest.mock import Mock
from basket_alignment_policy import BasketAlignmentDecision, MapStagingEdgeReacquirer
from basket_reacquisition import reacquisition_decision
from basket_yaw_search import BasketYawSearch
from basket_reverse_recovery import BasketReverseConfig, BasketReverseRecovery

HOLD = BasketAlignmentDecision('hold', 0, 0, 0, False, 'cropped edge unusable')


def test_exhausted_budget_cannot_be_overridden_by_search_or_reverse():
    blocked = BasketAlignmentDecision('blocked', 0, 0, 0, False, 'turn limit')
    search = Mock()
    reverse = NS(active=False, update=Mock())
    assert reacquisition_decision(None, blocked, search, reverse, (0, 0), 0, .8, .8, 0) is blocked
    search.update.assert_not_called()
    reverse.update.assert_not_called()


def test_active_reverse_never_runs_search_when_detection_flickers():
    search = Mock()
    reverse = NS(active=True, update=Mock(return_value='reverse'))
    for obs in (None, NS(narrow_side_fragment=True), None):
        assert reacquisition_decision(obs, HOLD, search, reverse, (0, 0), 0, .8, .8, 1) == 'reverse'
    search.update.assert_not_called()
    assert reverse.update.call_count == 3


def test_narrow_right_edge_searches_before_any_reverse():
    obs = NS(narrow_side_fragment=True, near_depth_m=.381, safety_depth_m=.350)
    search = BasketYawSearch()
    reverse = NS(active=False, update=Mock())
    for now in (0, .1, .2):
        result = reacquisition_decision(obs, HOLD, search, reverse, (0, 0), 0, .8, .8, now)
    assert result.state == 'yaw_search' and result.yaw_rate_rps < 0
    assert result.forward_mps == 0
    reverse.update.assert_not_called()


def test_too_close_cannot_trigger_yaw_search():
    obs = NS(narrow_side_fragment=True, near_depth_m=.17, safety_depth_m=.16)
    search = Mock()
    reverse = NS(active=False, update=Mock(return_value='bounded reverse'))
    assert reacquisition_decision(obs, HOLD, search, reverse, (0, 0), 0, .8, .8, 0) == 'bounded reverse'
    search.update.assert_not_called()


def test_overclose_aligned_decision_cannot_end_docking_or_start_yaw_search():
    search = Mock()
    reverse = BasketReverseRecovery(BasketReverseConfig(
        minimum_arrival_depth_m=.28, restore_depth_m=.30))
    obs = NS(near_depth_m=.237, safety_depth_m=.221, confidence=.99,
             narrow_side_fragment=False)
    aligned = BasketAlignmentDecision('aligned',0.,0.,3,True,'old upper-only arrival')
    for now in (0.,.4,.8):
        result = reacquisition_decision(obs,aligned,search,reverse,(0.,0.),0.,.8,1.,now)
        assert not result.aligned and result.yaw_rate_rps == 0.
    assert result.forward_mps == -.04
    search.update.assert_not_called()


def test_tracked_front_depth_overrides_raw_rebound_before_search_and_success():
    search = Mock()
    reverse = BasketReverseRecovery(BasketReverseConfig(
        minimum_arrival_depth_m=.28,restore_depth_m=.30))
    obs = NS(near_depth_m=.290,safety_depth_m=.244,confidence=.99,
             narrow_side_fragment=False)
    normal = BasketAlignmentDecision('aligned',0.,0.,3,True,'old front latch',.261,7.8)
    for now in (0.,.4,.8):
        result = reacquisition_decision(obs,normal,search,reverse,(0.,0.),0.,.8,1.,now)
        assert not result.aligned
    assert result.forward_mps == -.04
    search.update.assert_not_called()


def test_actual_edge_policy_depth_latch_and_recovery_arbitration_on_recorded_sequence():
    import numpy as np
    from basket_rgbd_detector import BasketObservation
    edge = MapStagingEdgeReacquirer(.30,5.)
    reverse = BasketReverseRecovery(BasketReverseConfig(
        minimum_arrival_depth_m=.28,restore_depth_m=.30))
    edge.streak=3
    edge.closest_front_depth_m=.261
    edge.approach_start_xy=(0.,0.)
    edge.approach_start_yaw_rad=0.
    edge.initial_yaw_rad=0.
    edge.partial_approach=True
    for frame,depth in enumerate((.261,.277,.290)):
        cue = BasketObservation(bbox_xyxy=(0,0,478,440),center_pixel=(239,220),
            mask_pixels=10000,area_fraction=.5,depth_m=.35,near_depth_m=depth,
            safety_depth_m=.244,depth_spread_m=.05,depth_pixels=3000,
            bearing_deg=-7.8,position_camera_m=(0.,0.,depth),confidence=.99,
            clipped=True,mask=np.ones((480,640),dtype=bool))
        normal = edge.update(cue,0.,(0.,0.))
        assert normal.aligned and normal.control_depth_m == .261
        result = reacquisition_decision(cue,normal,None,reverse,(0.,0.),0.,1.,1.,frame*.4)
        assert not result.aligned
    assert result.forward_mps == -.04 and reverse.stand_off_required
