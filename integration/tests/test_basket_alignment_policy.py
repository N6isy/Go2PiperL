from __future__ import annotations

import numpy as np

from basket_alignment_policy import (
    BasketAlignmentConfig,
    BasketAlignmentPolicy,
    MapStagingEdgeReacquirer,
)
from basket_rgbd_detector import BasketObservation


def observation(
    *,
    depth: float = 0.259,
    near_depth: float | None = None,
    safety_depth: float | None = None,
    bearing: float = 0.0,
    clipped: bool = False,
    bbox: tuple[int, int, int, int] = (180, 0, 460, 440),
) -> BasketObservation:
    return BasketObservation(
        bbox_xyxy=bbox,
        center_pixel=(200, 200),
        mask_pixels=10000,
        area_fraction=0.1,
        depth_m=depth,
        near_depth_m=(
            max(0.0, depth - 0.03)
            if near_depth is None
            else near_depth
        ),
        safety_depth_m=(
            max(0.0, depth - 0.05)
            if safety_depth is None
            else safety_depth
        ),
        depth_spread_m=0.05,
        depth_pixels=3000,
        bearing_deg=bearing,
        position_camera_m=(0.0, 0.0, depth),
        confidence=0.9,
        clipped=clipped,
        mask=np.ones((480, 640), dtype=bool),
    )


def settle(
    policy: BasketAlignmentPolicy, value: BasketObservation
) -> object:
    decision = None
    total = policy.config.stable_frames + 4
    for _ in range(total):
        decision = policy.update(value)
    return decision


def test_missing_target_holds_position() -> None:
    decision = BasketAlignmentPolicy().update(None)
    assert decision.state == "hold"
    assert decision.forward_mps == 0.0
    assert decision.yaw_rate_rps == 0.0


def test_actual_close_right_crop_approaches_without_chasing_centroid_at_yaw_limit():
    import math
    gate = MapStagingEdgeReacquirer(.30, 5)
    gate.initial_yaw_rad = 0.
    cue = observation(near_depth=.331, safety_depth=.287, bearing=9.1,
                      clipped=True, bbox=(150, 0, 640, 453))
    for _ in range(3):
        result = gate.update(cue, -math.radians(31), (0, 0))
    assert result.state == 'approach_partial'
    assert result.forward_mps == .018 and result.yaw_rate_rps == 0
    close = observation(near_depth=.299, safety_depth=.253, bearing=9,
                        clipped=True, bbox=(140, 0, 640, 455))
    assert gate.update(close, -math.radians(31), (.03, 0)).aligned


def test_central_depth_servo_keeps_emergency_and_motion_budget_guards():
    gate = MapStagingEdgeReacquirer(.30, 5)
    cue = observation(near_depth=.331, safety_depth=.287, bearing=9,
                      clipped=True, bbox=(150, 0, 640, 453))
    for _ in range(3):
        gate.update(cue, 0, (0, 0))
    assert gate.update(cue, 0, (.36, 0)).state == 'blocked'
    unsafe = observation(near_depth=.299, safety_depth=.17, bearing=9,
                         clipped=True, bbox=(150, 0, 640, 453))
    result = gate.update(unsafe, 0, (.03, 0))
    assert not result.aligned and result.forward_mps == result.yaw_rate_rps == 0


def test_central_servo_requires_yellow_mask_in_central_corridor():
    gate = MapStagingEdgeReacquirer(.30, 5)
    cue = observation(near_depth=.299, safety_depth=.253, bearing=9,
                      clipped=True, bbox=(150, 0, 640, 453))
    cue.mask[:, 256:384] = False
    for _ in range(3):
        result = gate.update(cue, 0, (0, 0))
    assert not result.aligned


def test_noncentral_turn_budget_exhaustion_is_terminal_not_infinite_hold():
    import math
    gate = MapStagingEdgeReacquirer(.30, 5)
    cue = observation(near_depth=.50, safety_depth=.46, bearing=20,
                      clipped=True, bbox=(340, 0, 640, 453))
    for _ in range(3):
        gate.update(cue, 0, (0, 0))
    result = gate.update(cue, -math.radians(31), (0, 0))
    assert result.state == 'blocked'
    assert result.forward_mps == result.yaw_rate_rps == 0


def test_central_servo_does_not_follow_depth_switch_to_farther_inner_wall():
    gate = MapStagingEdgeReacquirer(.30, 5)
    cue = observation(near_depth=.331, safety_depth=.287, bearing=9,
                      clipped=True, bbox=(150, 0, 640, 453))
    for _ in range(3):
        gate.update(cue, 0, (0, 0))
    wall = observation(near_depth=.411, safety_depth=.28, bearing=9,
                       clipped=True, bbox=(150, 0, 640, 453))
    result = gate.update(wall, 0, (.02, 0))
    assert result.state == 'blocked' and not result.aligned
    assert result.forward_mps == result.yaw_rate_rps == 0


def test_search_handoff_rearms_finished_edge_controller_with_existing_budget():
    edge = MapStagingEdgeReacquirer(.35, 5)
    for _ in range(3):
        edge.update(observation(depth=.54, near_depth=.50, safety_depth=.47,
            bearing=-8, clipped=True, bbox=(0, 0, 472, 300)), 0., (0., 0.))
    anchor = edge.approach_start_xy
    for _ in range(3):
        edge.update(observation(depth=.53, near_depth=.49, safety_depth=.46), 0., (.02, 0.))
    assert edge.finished
    edge.rearm_after_search()
    assert edge.approach_start_xy == anchor
    # Actual failure geometry: broad LEFT crop, not a new unknown yellow patch.
    cue = observation(depth=.48, near_depth=.404, safety_depth=.371,
                      bearing=-3.8, clipped=True, bbox=(0, 0, 619, 349))
    for _ in range(3):
        decision = edge.update(cue, 0., (.08, 0.))
    assert decision.state == 'approach_partial'
    assert decision.forward_mps == .018
    assert edge.approach_start_xy == anchor
    # A rearm cannot grant another 35 cm of translation.
    for x in (.18, .28):
        edge.update(cue, 0., (x, 0.))
    assert edge.update(cue, 0., (.36, 0.)).state == 'blocked'


def test_rearm_does_not_make_unknown_narrow_patch_motion_eligible():
    edge = MapStagingEdgeReacquirer(.35, 5)
    edge.rearm_after_search()
    cue = observation(depth=.5, bearing=25, clipped=True, bbox=(580, 0, 640, 180))
    for _ in range(5):
        decision = edge.update(cue, 0., (0., 0.))
    assert decision.forward_mps == 0 and decision.yaw_rate_rps == 0


def test_full_to_partial_handoff_reactivates_without_search_or_replenished_budget():
    edge = MapStagingEdgeReacquirer(.30, 5)
    left = observation(near_depth=.396, safety_depth=.36, bearing=-8,
                       clipped=True, bbox=(0, 0, 478, 367))
    for _ in range(3):
        edge.update(left, 0., (0., 0.))
    anchor = edge.approach_start_xy
    for _ in range(3):
        edge.update(observation(near_depth=.36, safety_depth=.32,
                                clipped=True, bbox=(0, 0, 640, 398)), 0., (.08, 0.))
    assert edge.finished
    # Actual near-range transition: basket remains across the centre, but
    # clipped centroid moves right. No reverse or centroid chase is needed.
    right = observation(near_depth=.295, safety_depth=.25, bearing=10,
                        clipped=True, bbox=(142, 36, 640, 480))
    for _ in range(3):
        result = edge.update(right, 0., (.20, 0.))
    assert result.aligned and result.forward_mps == result.yaw_rate_rps == 0
    assert edge.approach_start_xy == anchor


def test_repeated_full_partial_transitions_preserve_original_budget_and_depth_floor():
    edge = MapStagingEdgeReacquirer(.30, 5)
    cue = observation(near_depth=.40, safety_depth=.36, bearing=9,
                      clipped=True, bbox=(150, 0, 640, 440))
    for _ in range(3):
        edge.update(cue, 0., (0., 0.))
    for _ in range(3):
        edge.update(observation(near_depth=.38, safety_depth=.34), 0., (.05, 0.))
    assert edge.finished
    for x in (.15, .25):
        edge.update(observation(near_depth=.38, safety_depth=.34), 0., (x, 0.))
    for _ in range(3):
        result = edge.update(cue, 0., (.36, 0.))
    assert result.state == 'blocked' and not result.aligned
    assert edge.approach_start_xy == (0., 0.)
    wall = observation(near_depth=.49, safety_depth=.34, bearing=9,
                       clipped=True, bbox=(150, 0, 640, 440))
    assert edge.update(wall, 0., (.37, 0.)).forward_mps == 0


def test_full_handoff_does_not_authorize_small_unverified_partial_patch():
    edge = MapStagingEdgeReacquirer(.30, 5)
    for _ in range(3):
        edge.update(observation(near_depth=.50, safety_depth=.46), 0., (0., 0.))
    patch = observation(near_depth=.50, safety_depth=.46, bearing=25,
                        clipped=True, bbox=(580, 0, 640, 180))
    for _ in range(5):
        result = edge.update(patch, 0., (0., 0.))
    assert result.forward_mps == result.yaw_rate_rps == 0 and not result.aligned


def test_narrow_right_edge_cue_does_not_command_motion() -> None:
    policy = BasketAlignmentPolicy()
    decision = settle(
        policy,
        observation(
            depth=0.94,
            bearing=25.4,
            clipped=True,
            bbox=(580, 0, 640, 180),
        )
    )
    assert decision.state == "hold"
    assert decision.forward_mps == 0.0
    assert decision.yaw_rate_rps == 0.0
    assert "edge cue" in decision.reason


def test_map_staging_edge_can_turn_then_hand_off_to_complete_basket() -> None:
    gate = MapStagingEdgeReacquirer()
    cropped = observation(
        depth=0.59, near_depth=0.515, safety_depth=0.48,
        bearing=17.5, clipped=True, bbox=(374, 0, 640, 277),
    )
    assert gate.update(cropped, 0.0, (0.0, 0.0)).yaw_rate_rps == 0.0
    assert gate.update(cropped, 0.0, (0.0, 0.0)).yaw_rate_rps == 0.0
    turn = gate.update(cropped, 0.0, (0.0, 0.0))
    assert turn.state == "turn_reacquire"
    assert turn.forward_mps == 0.0
    assert turn.yaw_rate_rps < 0.0
    assert gate.update(cropped, -0.54, (0.0, 0.0)).yaw_rate_rps == 0.0
    full = observation(depth=0.5)
    assert gate.update(full, -0.54, (0.0, 0.0)).forward_mps == 0.0
    assert gate.update(full, -0.54, (0.0, 0.0)).forward_mps == 0.0
    assert gate.update(full, -0.54, (0.0, 0.0)) is None


def test_map_staging_edge_turn_rejects_small_or_close_patch() -> None:
    gate = MapStagingEdgeReacquirer()
    small = observation(
        depth=0.59, near_depth=0.515, safety_depth=0.48,
        bearing=25.0, clipped=True, bbox=(580, 0, 640, 180),
    )
    for _ in range(4):
        assert gate.update(small, 0.0, (0.0, 0.0)).yaw_rate_rps == 0.0
    close = observation(
        depth=0.30, near_depth=0.27, safety_depth=0.20,
        bearing=17.5, clipped=True, bbox=(374, 0, 640, 277),
    )
    assert gate.update(close, 0.0, (0.0, 0.0)).yaw_rate_rps == 0.0


def test_after_bounded_reverse_a_stable_partial_edge_can_turn_to_reacquire() -> None:
    gate = MapStagingEdgeReacquirer(
        success_depth_m=0.35,
        stop_bearing_deg=5.0,
        minimum_edge_width_fraction=0.20,
    )
    farther_edge = observation(
        depth=0.53, near_depth=0.49, safety_depth=0.46,
        bearing=20.4, clipped=True, bbox=(508, 203, 640, 480),
    )
    for _ in range(2):
        assert gate.update(farther_edge, 0.0, (0.0, 0.0)).state == "hold"
    decision = gate.update(farther_edge, 0.0, (0.0, 0.0))
    assert decision.state == "turn_reacquire"
    assert decision.yaw_rate_rps < 0.0


def test_map_staging_edge_turn_stops_on_wrong_direction_or_loss() -> None:
    cropped = observation(
        depth=0.59, near_depth=0.515, safety_depth=0.48,
        bearing=17.5, clipped=True, bbox=(374, 0, 640, 277),
    )
    gate = MapStagingEdgeReacquirer()
    for _ in range(3):
        gate.update(cropped, 0.0, (0.0, 0.0))
    assert gate.update(None, -0.1, (0.0, 0.0)).yaw_rate_rps == 0.0
    assert gate.update(cropped, +0.08, (0.0, 0.0)).yaw_rate_rps == 0.0


def test_map_staging_partial_basket_approaches_and_stops_without_full_view() -> None:
    gate = MapStagingEdgeReacquirer()
    broad = observation(
        depth=0.42, near_depth=0.36, safety_depth=0.32,
        bearing=8.0, clipped=True, bbox=(200, 0, 640, 450),
    )
    for _ in range(2):
        assert gate.update(broad, 0.0, (0.0, 0.0)).forward_mps == 0.0
    assert gate.update(broad, 0.0, (0.0, 0.0)).state == "approach_partial"
    nearer = observation(
        depth=0.35, near_depth=0.29, safety_depth=0.25,
        bearing=7.0, clipped=True, bbox=(200, 0, 640, 450),
    )
    assert gate.update(nearer, 0.0, (0.07, 0.0)).forward_mps > 0.0
    arrived = observation(
        depth=0.29, near_depth=0.23, safety_depth=0.20,
        bearing=6.0, clipped=True, bbox=(200, 0, 640, 450),
    )
    result = gate.update(arrived, 0.0, (0.13, 0.0))
    assert result.aligned
    assert result.forward_mps == 0.0


def test_map_staging_partial_basket_stops_after_travel_limit_or_target_loss() -> None:
    broad = observation(
        depth=0.50, near_depth=0.44, safety_depth=0.40,
        bearing=8.0, clipped=True, bbox=(200, 0, 640, 450),
    )
    gate = MapStagingEdgeReacquirer()
    for _ in range(3):
        gate.update(broad, 0.0, (0.0, 0.0))
    for x in (.1, .2, .3):
        gate.update(broad, 0., (x, 0.))
    assert gate.update(broad, 0.0, (0.35, 0.0)).state == "hold"
    assert gate.update(None, 0.0, (0.35, 0.0)).forward_mps == 0.0


def test_partial_basket_reenters_turn_after_forward_drift() -> None:
    gate = MapStagingEdgeReacquirer(success_depth_m=0.40, stop_bearing_deg=5.0)
    broad = observation(
        depth=0.53, near_depth=0.45, safety_depth=0.42,
        bearing=7.2, clipped=True, bbox=(138, 0, 640, 315),
    )
    for _ in range(3):
        gate.update(broad, 0.0, (0.0, 0.0))
    assert gate.partial_approach
    slipped = observation(
        depth=0.50, near_depth=0.41, safety_depth=0.37,
        bearing=16.5, clipped=True, bbox=(344, 0, 640, 375),
    )
    decision = gate.update(slipped, 0.07, (0.04, 0.0))
    assert decision.state == "turn_reacquire"
    assert decision.forward_mps == 0.0
    assert decision.yaw_rate_rps < 0.0
    halfway = observation(
        depth=0.49, near_depth=0.40, safety_depth=0.36,
        bearing=10.0, clipped=True, bbox=(210, 0, 640, 385),
    )
    assert gate.update(halfway, -0.07, (0.04, 0.0)).state == "turn_reacquire"
    centred = observation(
        depth=0.48, near_depth=0.39, safety_depth=0.35,
        bearing=4.0, clipped=True, bbox=(150, 0, 640, 390),
    )
    assert gate.update(centred, -0.14, (0.04, 0.0)).aligned


def test_forward_limit_still_permits_turn_and_does_not_reset_budget():
    gate = MapStagingEdgeReacquirer(success_depth_m=.35, stop_bearing_deg=5)
    broad = observation(depth=.50, near_depth=.44, safety_depth=.40,
        bearing=8, clipped=True, bbox=(200, 0, 640, 450))
    for _ in range(3):
        gate.update(broad, 0, (0, 0))
    for x in (.1, .2, .3):
        gate.update(broad, 0., (x, 0.))
    # Already at travel limit, basket still to image-right (actual failure).
    slipped = observation(depth=.50, near_depth=.38, safety_depth=.33,
        bearing=13, clipped=True, bbox=(242, 0, 640, 397))
    turn = gate.update(slipped, -.05, (.36, 0))
    assert turn.state == 'turn_reacquire'
    assert turn.forward_mps == 0 and turn.yaw_rate_rps < 0
    centred = observation(depth=.50, near_depth=.38, safety_depth=.33,
        bearing=4, clipped=True, bbox=(150, 0, 640, 397))
    hold = gate.update(centred, -.15, (.36, 0))
    assert hold.forward_mps == 0 and hold.yaw_rate_rps == 0
    assert not hold.aligned  # Rotation cannot waive the remaining distance.
    assert gate.approach_start_xy == (0, 0)
    arrived = observation(depth=.46, near_depth=.34, safety_depth=.30,
        bearing=4, clipped=True, bbox=(150, 0, 640, 397))
    assert gate.update(arrived, -.15, (.36, 0)).aligned
    assert gate.update(None, -.15, (.36, 0)).yaw_rate_rps == 0


def test_forward_limit_does_not_waive_turn_angle_or_close_depth_guard():
    gate = MapStagingEdgeReacquirer(success_depth_m=.35, stop_bearing_deg=5)
    broad = observation(depth=.50, near_depth=.44, safety_depth=.40,
        bearing=8, clipped=True, bbox=(200, 0, 640, 450))
    for _ in range(3):
        gate.update(broad, 0, (0, 0))
    slipped = observation(depth=.50, near_depth=.38, safety_depth=.33,
        bearing=13, clipped=True, bbox=(242, 0, 640, 397))
    assert gate.update(slipped, -.54, (.36, 0)).yaw_rate_rps == 0
    close = observation(depth=.20, near_depth=.17, safety_depth=.17,
        bearing=13, clipped=True, bbox=(242, 0, 640, 397))
    assert gate.update(close, -.1, (.36, 0)).yaw_rate_rps == 0


def test_early_stop_depth_requires_heading_alignment() -> None:
    policy = BasketAlignmentPolicy(BasketAlignmentConfig(
        success_max_depth_m=0.40, success_max_bearing_deg=5.0,
    ))
    off_axis = observation(depth=0.44, near_depth=0.39, safety_depth=0.36,
                           bearing=14.0)
    assert settle(policy, off_axis).state == "turn"
    assert policy.update(observation(depth=0.44, near_depth=0.39,
                                     safety_depth=0.36, bearing=4.0)).state == "turn"
    for _ in range(3):
        final = policy.update(observation(depth=0.44, near_depth=0.39,
                                          safety_depth=0.36, bearing=4.0))
    assert final.aligned


def test_wide_one_sided_yellow_patch_does_not_command_motion() -> None:
    policy = BasketAlignmentPolicy()
    decision = settle(
        policy,
        observation(depth=0.75, clipped=True, bbox=(0, 110, 201, 310)),
    )
    assert decision.state == "hold"
    assert decision.forward_mps == 0.0
    assert decision.yaw_rate_rps == 0.0
    assert not decision.aligned


def test_verified_full_basket_can_be_tracked_after_edge_crop() -> None:
    policy = BasketAlignmentPolicy()
    full = observation(depth=0.42, near_depth=0.333, safety_depth=0.296,
                       bearing=1.2, bbox=(20, 10, 620, 450))
    assert settle(policy, full).state == "approach"
    cropped = observation(depth=0.46, near_depth=0.294, safety_depth=0.255,
                          bearing=4.2, clipped=True, bbox=(64, 0, 640, 455))
    decision = policy.update(cropped)
    assert decision.state == "approach"
    assert 0.0 < decision.forward_mps <= policy.config.minimum_forward_mps
    assert decision.yaw_rate_rps == 0.0
    assert not decision.aligned


def test_tracked_edge_reaches_front_depth_stop_without_angle_requirement() -> None:
    policy = BasketAlignmentPolicy()
    settle(policy, observation(depth=0.42, near_depth=0.333,
                               safety_depth=0.296, bearing=1.2,
                               bbox=(20, 10, 620, 450)))
    decision = None
    for near in (0.294, 0.275, 0.252, 0.235, 0.232):
        decision = policy.update(observation(
            depth=0.42, near_depth=near, safety_depth=near - 0.035,
            bearing=5.0, clipped=True, bbox=(64, 0, 640, 455),
        ))
        if decision.aligned:
            break
    assert decision is not None
    assert decision.aligned
    assert decision.forward_mps == 0.0
    assert decision.yaw_rate_rps == 0.0


def test_wide_edge_before_full_basket_lock_cannot_start_motion() -> None:
    policy = BasketAlignmentPolicy()
    decision = settle(policy, observation(
        depth=0.42, near_depth=0.333, safety_depth=0.296,
        bearing=1.2, clipped=True, bbox=(64, 0, 640, 455),
    ))
    assert decision.state == "hold"
    assert decision.forward_mps == 0.0


def test_tracked_edge_rejects_a_depth_jump_to_another_yellow_object() -> None:
    policy = BasketAlignmentPolicy()
    settle(policy, observation(depth=0.42, near_depth=0.333,
                               safety_depth=0.296, bbox=(20, 10, 620, 450)))
    decision = policy.update(observation(
        depth=0.8, near_depth=0.65, safety_depth=0.60, bearing=3.0,
        clipped=True, bbox=(64, 0, 640, 455),
    ))
    assert decision.state == "hold"
    assert decision.forward_mps == 0.0


def test_tracked_edge_times_out_without_a_complete_basket() -> None:
    policy = BasketAlignmentPolicy(BasketAlignmentConfig(max_tracked_edge_frames=2))
    settle(policy, observation(depth=0.42, near_depth=0.333,
                               safety_depth=0.296, bbox=(20, 10, 620, 450)))
    cropped = observation(depth=0.46, near_depth=0.294, safety_depth=0.255,
                          bearing=4.2, clipped=True, bbox=(64, 0, 640, 455))
    assert policy.update(cropped).state == "approach"
    assert policy.update(cropped).state == "approach"
    assert policy.update(cropped).state == "hold"


def test_bbox_clipping_is_not_a_success_condition() -> None:
    policy = BasketAlignmentPolicy()
    decision = settle(
        policy,
        observation(
            depth=0.259,
            bearing=2.5,
            clipped=True,
            bbox=(0, 0, 640, 475),
        )
    )
    assert decision.state == "aligned"
    assert decision.aligned


def test_centered_far_target_approaches_slowly() -> None:
    policy = BasketAlignmentPolicy()
    decision = settle(
        policy, observation(depth=0.95, bbox=(180, 0, 460, 240))
    )
    assert decision.state == "approach"
    assert decision.forward_mps == 0.05
    assert decision.yaw_rate_rps == 0.0


def test_vertical_top_clipping_does_not_block_approach() -> None:
    policy = BasketAlignmentPolicy()
    decision = settle(
        policy,
        observation(depth=0.80, clipped=True, bbox=(180, 0, 460, 250)),
    )
    assert decision.state == "approach"
    assert decision.forward_mps > 0.0


def test_small_bearing_error_is_corrected_during_continuous_approach() -> None:
    policy = BasketAlignmentPolicy()
    decision = settle(
        policy,
        observation(depth=0.80, bearing=6.0, bbox=(180, 0, 460, 260)),
    )
    assert decision.state == "approach"
    assert decision.forward_mps > 0.0
    assert decision.yaw_rate_rps < 0.0


def test_large_bearing_error_turns_without_translation() -> None:
    policy = BasketAlignmentPolicy()
    decision = settle(
        policy,
        observation(depth=0.80, bearing=20.0, bbox=(180, 0, 460, 260)),
    )
    assert decision.state == "turn"
    assert decision.forward_mps == 0.0
    assert decision.yaw_rate_rps < 0.0


def test_minimum_depth_is_a_hard_stop() -> None:
    decision = BasketAlignmentPolicy().update(
        observation(depth=0.20, bbox=(180, 0, 460, 440))
    )
    assert decision.state == "hold"
    assert decision.forward_mps == 0.0


def test_target_depth_does_not_depend_on_bbox_bottom() -> None:
    policy = BasketAlignmentPolicy()
    decision = settle(
        policy, observation(depth=0.259, bbox=(180, 0, 460, 300))
    )
    assert decision.state == "aligned"
    assert decision.aligned


def test_near_approach_band_uses_reduced_forward_speed() -> None:
    policy = BasketAlignmentPolicy()
    decision = settle(policy, observation(depth=0.30))
    assert decision.state == "approach"
    assert decision.forward_mps == 0.018


def test_rolling_median_rejects_one_depth_outlier_without_pulse_stop() -> None:
    policy = BasketAlignmentPolicy(BasketAlignmentConfig(stable_frames=3))
    policy.update(observation(depth=0.60))
    policy.update(observation(depth=1.50))
    decision = policy.update(observation(depth=0.60))
    assert decision.state == "approach"
    assert decision.forward_mps > 0.0


def test_requires_consecutive_stable_frames() -> None:
    policy = BasketAlignmentPolicy(BasketAlignmentConfig(stable_frames=3))
    assert not policy.update(observation()).aligned
    assert not policy.update(observation()).aligned
    assert policy.update(observation()).aligned
    assert policy.update(None).stable_count == 0


def test_forward_command_ramps_without_intermediate_stop() -> None:
    policy = BasketAlignmentPolicy(BasketAlignmentConfig(stable_frames=1))
    first = policy.update(observation(depth=0.80))
    second = policy.update(observation(depth=0.80))
    third = policy.update(observation(depth=0.80))
    assert first.forward_mps == 0.015
    assert second.forward_mps == 0.03
    assert third.forward_mps == 0.045


def test_target_loss_stops_immediately() -> None:
    policy = BasketAlignmentPolicy(BasketAlignmentConfig(stable_frames=1))
    assert policy.update(observation(depth=0.80)).forward_mps > 0.0
    lost = policy.update(None)
    assert lost.state == "hold"
    assert lost.forward_mps == 0.0
    assert lost.yaw_rate_rps == 0.0


def test_approach_stream_has_no_periodic_zero_velocity_pulses() -> None:
    policy = BasketAlignmentPolicy(BasketAlignmentConfig(stable_frames=3))
    decisions = []
    for depth in np.linspace(0.80, 0.31, 30):
        decisions.append(policy.update(observation(depth=float(depth))))

    moving = decisions[2:]
    assert moving
    assert all(item.state == "approach" for item in moving)
    assert all(item.forward_mps > 0.0 for item in moving)
    assert all(item.aligned is False for item in moving)


def test_arrival_ignores_bearing_when_basket_fills_view() -> None:
    policy = BasketAlignmentPolicy(BasketAlignmentConfig(stable_frames=3))
    decision = None
    for _ in range(3):
        decision = policy.update(
            observation(depth=0.30, near_depth=0.23, bearing=18.0)
        )
    assert decision is not None
    assert decision.state == "aligned"
    assert decision.aligned
    assert decision.forward_mps == 0.0
    assert decision.yaw_rate_rps == 0.0


def test_inner_wall_depth_switch_cannot_resume_or_accelerate() -> None:
    policy = BasketAlignmentPolicy(BasketAlignmentConfig(stable_frames=1))
    first = policy.update(
        observation(depth=0.50, near_depth=0.26, safety_depth=0.21)
    )
    settled = policy.update(
        observation(depth=0.50, near_depth=0.26, safety_depth=0.21)
    )
    switched = policy.update(
        observation(depth=0.50, near_depth=0.40, safety_depth=0.22)
    )
    assert first.state == "approach"
    assert switched.state == "approach"
    assert switched.control_depth_m == first.control_depth_m == 0.26
    assert switched.forward_mps <= settled.forward_mps


def test_recorded_close_approach_latches_at_first_valid_front_edge() -> None:
    policy = BasketAlignmentPolicy(BasketAlignmentConfig(stable_frames=3))
    # Extracted from the 2026-09-22 live run.  Values jump to the basket's
    # inner wall after frame 83, but the control estimate must not jump with it.
    samples = (
        (0.273, 0.226, -0.1),
        (0.255, 0.212, 0.0),
        (0.247, 0.203, 0.7),
        (0.246, 0.201, 1.0),
        (0.256, 0.207, 2.2),
        (0.252, 0.204, 1.7),
        (0.256, 0.200, 4.1),
        (0.299, 0.204, 2.9),
        (0.364, 0.205, 3.1),
        (0.383, 0.213, 2.7),
        (0.396, 0.236, 2.8),
        (0.395, 0.247, 2.7),
        (0.378, 0.244, 3.2),
        (0.236, 0.216, 4.7),
        (0.236, 0.213, 4.3),
    )
    decision = None
    control_depths = []
    for near, safety, bearing in samples:
        decision = policy.update(
            observation(
                depth=0.50,
                near_depth=near,
                safety_depth=safety,
                bearing=bearing,
            )
        )
        if decision.control_depth_m is not None:
            control_depths.append(decision.control_depth_m)
        if decision.aligned:
            break

    assert decision is not None
    assert decision.aligned
    assert decision.state == "aligned"
    assert decision.control_depth_m is not None
    assert decision.control_depth_m <= 0.24
    assert all(
        current <= previous
        for previous, current in zip(control_depths, control_depths[1:])
    )
