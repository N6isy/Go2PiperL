"""Offline policy replay and execution of the real gateway method with fake I/O."""
import ast
import math
import os
from pathlib import Path
from types import SimpleNamespace

import pytest

from lateral_completion_policy import LateralCompletionGuard
from lateral_drift_control import lateral_command
from segmented_lateral_policy import SegmentedLateralPolicy


def policy():
    return SegmentedLateralPolicy(0., .18)


def ready_to_align(p, error=6.):
    y=math.radians(error)
    assert p.step(.1,.01,y,.03,.05).phase=='settle'
    assert p.step(.2,.01,y,0.,0.).phase=='settle'
    assert p.step(.8,.01,y,0.,0.).phase=='align'
    return y


def test_continuous_shift_does_not_pause_every_three_cm_or_1_2_seconds():
    p=policy()
    for t,progress in [(1.,.031),(2.,.065),(3.,.10),(4.,.14),(5.,.179)]:
        assert p.step(t,progress,math.radians(2.),.035,.01).phase=='shift'
    assert p.segments==1 and p.target==.18
    assert p.translation_time==pytest.approx(5.)


@pytest.mark.parametrize('sign',[-1,1])
def test_outside_coarse_band_rotates_opposite_error_without_translation(sign):
    p=policy()
    y=ready_to_align(p,sign*6.)
    d=p.step(.85,.01,y,0.,0.)
    assert d.phase=='align' and d.yaw_rate*y<0 and abs(d.yaw_rate)==.08
    assert p.translation_time==pytest.approx(.1)


def test_final_distance_requires_stop_heading_correction_and_post_turn_settle():
    p=policy()
    y=math.radians(6.)
    assert p.step(.1,.181,y,.04,.05).phase=='settle'
    p.step(.2,.183,y,0.,0.)
    assert p.step(.8,.183,y,0.,0.).phase=='align'
    assert p.step(1.,.183,math.radians(.1),0.,.05).phase=='align'
    assert p.step(1.06,.183,math.radians(.1),0.,.05).phase=='align'
    assert p.step(1.12,.183,math.radians(.1),0.,.05).phase=='settle_aligned'
    p.step(1.22,.183,math.radians(.1),0.,0.)
    assert p.step(1.9,.183,math.radians(.1),0.,0.).phase=='done'


def test_settle_requires_measured_stillness_and_times_out_if_not_stationary():
    p=policy()
    p.step(.1,.18,0.,.05,0.)
    assert p.step(.8,.18,0.,.03,0.).phase=='settle'
    assert p.step(2.2,.18,0.,.03,0.).stop_reason=='settle_timeout'


def test_motion_after_stability_resets_stable_window():
    p=policy()
    p.step(.1,.18,0.,.05,0.)
    p.step(.2,.18,0.,0.,0.)
    p.step(.6,.18,0.,0.,.1)
    p.step(.7,.18,0.,0.,0.)
    assert p.step(.8,.18,0.,0.,0.).phase=='settle'
    assert p.phase=='settle'


def test_recenter_stall_and_absolute_deadlines_are_finite():
    p=policy()
    y=ready_to_align(p)
    assert p.step(2.9,.01,y,0.,0.).stop_reason=='align_stalled'
    p=policy()
    y=ready_to_align(p,7.)
    for t in range(1,7):
        assert p.step(float(t),.01,y-math.radians(.31*t),0.,0.).stop_reason is None
    assert p.step(6.9,.01,y-math.radians(2.),0.,0.).stop_reason=='align_timeout'
    assert policy().step(61.,0.,0.,0.,0.).stop_reason=='wall_timeout'


def test_no_motion_is_stopped_by_original_active_motion_guard_not_routine_pause():
    p=policy()
    assert p.step(1.21,0.,0.,0.,0.).phase=='shift'
    assert LateralCompletionGuard(0.,.18,.05,7.).stop_reason(4.01,0.)=='stalled'


def test_segment_limit_does_not_retry_forever():
    p=policy()
    now=0.
    for _ in range(12):
        now+=.1
        p.step(now,0.,math.radians(5.1),.03,.05)
        p.step(now+.1,0.,math.radians(4.9),0.,0.)
        result=p.step(now+.7,0.,math.radians(4.9),0.,0.)
        now+=.7
    assert result.stop_reason=='segment_limit'


@pytest.mark.parametrize('index',range(6))
@pytest.mark.parametrize('bad',[math.nan,math.inf,-math.inf])
def test_invalid_inputs_stop_and_latch(index,bad):
    p=policy()
    args=[.1,0.,0.,0.,0.,.08]
    args[index]=bad
    assert p.step(*args).stop_reason=='invalid_feedback'
    assert p.step(.2,0.,0.,0.,0.).stop_reason=='invalid_feedback'


def test_active_translation_stall_budget_is_not_reset_by_pauses():
    p=policy()
    g=LateralCompletionGuard(0.,.18,.05,7.)
    for i in range(300):
        now=i*.05
        decision=p.step(now,0.,0.,0.,0.)
        reason=g.stop_reason(p.translation_time,0.)
        if reason:
            assert reason=='stalled' and p.translation_time>4.
            break
        assert decision.stop_reason is None
    else:
        pytest.fail('unchanged active-motion stall budget was not enforced')


def test_synthetic_sideways_yaw_coupling_completes_without_exceeding_original_yaw_limit():
    p=policy()
    g=LateralCompletionGuard(0.,.18,.05,7.)
    progress=y=0.
    speed=rate=0.
    worst=0.
    for i in range(1200):
        d=p.step(i*.05,progress,y,speed,rate)
        assert d.stop_reason is None
        assert g.stop_reason(p.translation_time,progress) is None
        worst=max(worst,abs(math.degrees(y)))
        assert worst<8.
        if d.phase=='done':
            assert progress>=.17 and abs(math.degrees(y))<=5.
            assert p.segments>1
            break
        speed=.035 if d.phase=='shift' else 0.
        rate=-.075 if d.phase=='shift' else d.yaw_rate
        progress+=speed*.05
        y+=rate*.05
    else:
        pytest.fail('synthetic segmented shift did not finish')


def gateway():
    path=Path(__file__).parents[1]/'go2_sport_task_gateway.py'
    tree=ast.parse(path.read_text())
    cls=next(node for node in tree.body if isinstance(node,ast.ClassDef) and node.name=='VisualFollowGateway')
    method=next(node for node in cls.body if isinstance(node,ast.FunctionDef) and node.name=='_advance_task')
    namespace=dict(math=math,os=os,lateral_command=lateral_command,
                   LateralCompletionGuard=LateralCompletionGuard,
                   SegmentedLateralPolicy=SegmentedLateralPolicy,
                   angle_delta=lambda a,b:math.atan2(math.sin(a-b),math.cos(a-b)))
    exec(compile(ast.Module(body=[method],type_ignores=[]),str(path),'exec'),namespace)
    events=[]
    args=SimpleNamespace(post_turn_lateral_max_forward_drift=.05,
        post_turn_lateral_max_yaw_drift_degrees=8.,post_turn_lateral_distance=.18,
        post_turn_lateral_correction_max_yaw_rate=.08,lidar_max_age=.6,
        minimum_lidar_sweep_clearance=.12,post_turn_lateral_speed=.05,
        post_turn_lateral_forward_gain=.5,post_turn_lateral_yaw_gain=.8,
        post_turn_lateral_correction_max_forward=.025,post_lateral_forward_distance=.10)
    logger=SimpleNamespace(info=lambda *a:None,warn=lambda *a:None)
    n=SimpleNamespace(task_phase='post_turn_lateral',latest_state_time=.1,
        post_turn_lateral_start_position=(0.,0.),post_turn_lateral_start_yaw=0.,
        latest_position=(0.,-.01),latest_yaw=0.,side_turn_sign=1.,args=args,
        latest_horizontal_speed=0.,latest_heading_rate=0.,latest_lidar_time=.1,
        post_turn_lateral_policy=policy(),post_turn_lateral_last_log=0.,
        post_turn_lateral_completion_guard=LateralCompletionGuard(0.,.18,.05,7.),
        _publish_stop=lambda:events.append(('stop',)),
        _publish_move=lambda *v:events.append(('move',*v)),
        _latch_stop=lambda reason:events.append(('fault',reason)),
        get_logger=lambda:logger,_lidar_sweep_clearance=lambda *a:1.)
    return n,events,namespace['_advance_task']


@pytest.mark.parametrize('position,yaw,reason',[
    ((0.,.03),0.,'wrong_direction'),((.051,-.01),0.,'forward_drift'),
    ((0.,-.01),math.radians(8.1),'yaw_drift'),((math.nan,0.),0.,'invalid_sport_pose')])
def test_real_gateway_hard_guards_precede_new_policy(position,yaw,reason):
    n,events,advance=gateway()
    n.latest_position,n.latest_yaw=position,yaw
    advance(n,.1)
    assert events[0][0]=='fault' and reason in events[0][1]
    assert not any(e[0]=='move' for e in events)


def test_real_gateway_shift_does_not_mix_rotation():
    n,events,advance=gateway()
    n.latest_yaw=math.radians(-1.)
    advance(n,.1)
    assert events[-1][0]=='move' and events[-1][2]<0 and events[-1][3]==0.


@pytest.mark.parametrize('clearance',[None,.05,math.nan])
def test_real_gateway_recenter_requires_clear_sweep(clearance):
    n,events,advance=gateway()
    n.latest_yaw=ready_to_align(n.post_turn_lateral_policy)
    n.latest_state_time=n.latest_lidar_time=.9
    n._lidar_sweep_clearance=lambda *a:clearance
    advance(n,.9)
    assert events[-1]==('fault','post_turn_lateral_align_sweep_blocked')


def test_real_gateway_recenter_is_rotation_only_and_no_bypass(monkeypatch):
    n,events,advance=gateway()
    n.latest_yaw=ready_to_align(n.post_turn_lateral_policy,-6.)
    n.latest_state_time=n.latest_lidar_time=.9
    advance(n,.9)
    assert events[-1]==('move',0.,0.,.08)
    monkeypatch.setenv('BRINGUP_IGNORE_TURN_LIDAR','1')
    events.clear()
    advance(n,.95)
    assert events[-1]==('fault','post_turn_lateral_align_lidar_unavailable')


def test_real_gateway_does_not_handoff_on_distance_without_settling():
    n,events,advance=gateway()
    n.latest_position=(0.,-.181)
    n.latest_horizontal_speed=.04
    advance(n,.1)
    assert n.task_phase=='post_turn_lateral' and events==[('stop',)]


def test_real_gateway_rejects_stale_state_before_any_motion():
    n,events,advance=gateway()
    advance(n,1.)
    assert events==[('fault','sport_state_stale_during_post_turn_lateral')]


def test_single_gait_dip_into_inner_band_cannot_trigger_correction_stop():
    p=policy()
    ready_to_align(p)
    for t,y in [(1.,5.8),(1.05,2.8),(1.1,5.7),(1.15,5.9)]:
        assert p.step(t,.04,math.radians(y),.02,.1).phase=='align'


def test_correction_stop_uses_multiple_samples_in_coarse_inner_band():
    p=policy()
    ready_to_align(p)
    assert p.step(1.,.04,math.radians(2.8),.01,.02).phase=='align'
    assert p.step(1.06,.04,math.radians(2.8),.01,.02).phase=='align'
    assert p.step(1.12,.04,math.radians(2.8),.01,.02).phase=='settle_aligned'


def test_rebound_after_two_corrections_stops_instead_of_looping_same_segment():
    p=policy()
    ready_to_align(p)
    for t in [1.,1.06,1.12]:p.step(t,.04,math.radians(.1),0.,0.)
    p.step(1.22,.04,math.radians(5.7),0.,0.)
    assert p.step(1.9,.04,math.radians(5.7),0.,0.).phase=='align'
    for t in [2.,2.06,2.12]:p.step(t,.04,math.radians(.1),0.,0.)
    p.step(2.22,.04,math.radians(5.7),0.,0.)
    assert p.step(2.9,.04,math.radians(5.7),0.,0.).stop_reason=='align_retry_limit'


def test_stop_settling_has_its_own_timeout_and_still_counts_towards_wall_budget():
    p=policy()
    ready_to_align(p)
    assert p.align_cycle_started==.8
    for t in [1.,1.06,1.12]:p.step(t,.04,math.radians(.1),0.,0.)
    assert p.step(6.81,.04,math.radians(1.7),0.,0.).stop_reason=='settle_timeout'


def test_correction_retries_do_not_reset_active_or_wall_budget():
    p=policy()
    ready_to_align(p)
    for i in range(1,61):
        p.step(.8+i*.05,.04,math.radians(6.-i*.05),0.,.05)
    for t in [3.85,3.91,3.97]:p.step(t,.04,math.radians(2.8),0.,.05)
    p.step(4.1,.04,math.radians(5.7),0.,0.)
    assert p.step(4.7,.04,math.radians(5.7),0.,0.).phase=='align'
    assert p.align_cycle_started==.8 and p.align_active_time>3.
    for i in range(1,61):
        result=p.step(4.7+i*.05,.04,math.radians(5.7-i*.04),0.,.05)
        if result.stop_reason:
            assert result.stop_reason=='align_timeout'
            break
    else: pytest.fail('two active correction bursts must share the 6s budget')
    p=policy()
    ready_to_align(p)
    assert p.step(8.81,.04,math.radians(4.),0.,0.).stop_reason=='align_cycle_timeout'


@pytest.mark.parametrize('sign',[-1,1])
def test_recorded_one_to_two_degree_rebound_resumes_without_precision_correction(sign):
    p=policy()
    assert p.step(.1,.031,math.radians(sign*.8),.03,.05).phase=='shift'
    p.step(.2,.032,math.radians(sign*1.7),0.,0.)
    assert p.step(.8,.032,math.radians(sign*2.1),0.,0.).phase=='shift'
    assert p.phase=='shift' and p.align_attempts==0
    assert p.step(.85,.033,math.radians(sign*2.1),.01,0.).phase=='shift'


@pytest.mark.parametrize('sign',[-1,1])
def test_final_distance_accepts_coarse_heading_after_measured_settle(sign):
    p=policy()
    yaw=math.radians(sign*4.9)
    assert p.step(.1,.181,yaw,.04,.05).phase=='settle'
    p.step(.2,.183,yaw,0.,0.)
    assert p.step(.8,.183,yaw,0.,0.).phase=='done'
    assert p.align_attempts==0


def test_cumulative_five_degree_error_pauses():
    p=policy()
    assert p.step(.1,.01,math.radians(5.1),.03,.05).phase=='settle'


def test_goal_requires_target_observation_before_accepting_one_cm_rebound():
    p=policy()
    assert p.step(.1,.175,0.,.04,0.).phase=='shift'
    assert p.step(.2,.181,0.,.04,0.).phase=='settle'
    p.step(.3,.179,0.,0.,0.)
    assert p.step(1.,.175,0.,0.,0.).phase=='done'


def test_more_than_one_cm_real_retreat_requires_another_approach():
    p=policy()
    p.step(.1,.181,0.,.04,0.)
    p.step(.2,.169,0.,0.,0.)
    assert p.step(.8,.169,0.,0.,0.).phase=='settle'
    assert p.phase=='shift' and not p.arrival_seen
    assert p.step(.9,.171,0.,.01,0.).phase=='shift'


def test_yaw_pause_does_not_count_as_having_reached_target():
    p=policy()
    p.step(.1,.175,math.radians(5.1),.03,.05)
    p.step(.2,.175,math.radians(4.9),0.,0.)
    p.step(.8,.175,math.radians(4.9),0.,0.)
    assert p.phase=='shift' and not p.arrival_seen


@pytest.mark.parametrize('sign',[-1,1])
def test_real_gateway_hands_off_at_about_ninety_degrees_using_actual_heading(sign):
    n,events,advance=gateway()
    n.task_phase='side_turn_left' if sign>0 else 'side_turn_right'
    n.side_turn_sign=sign
    n.side_turn_start_position=n.latest_position=(0.,0.)
    n.side_turn_start_yaw=0.
    n.latest_yaw=math.radians(sign*90.1)
    n.latest_clearance_time=.1
    n.latest_visible_clearance=(1.,1.)
    for key,value in dict(turn_clearance_max_age=.75,turn_emergency_clearance=.45,
                          post_center_turn_degrees=97.,post_center_max_drift=.10,
                          post_center_turn_tolerance_degrees=7.,lidar_emergency_clearance=.06,
                          post_turn_lateral_timeout=7.,post_turn_lateral_segment_distance=.03,
                          post_turn_lateral_pause_yaw_degrees=3.).items():
        setattr(n.args,key,value)
    advance(n,.1)
    assert n.task_phase=='post_turn_lateral'
    assert n.post_turn_lateral_start_yaw==n.latest_yaw
    assert events==[('stop',)]*3


def test_real_gateway_next_forward_anchors_actual_coarse_heading_not_old_turn_target():
    n,events,advance=gateway()
    n.latest_position=(0.,-.183)
    n.latest_yaw=math.radians(4.9)
    p=n.post_turn_lateral_policy
    p.step(.1,.183,n.latest_yaw,.04,.05)
    p.step(.2,.183,n.latest_yaw,0.,0.)
    n.latest_state_time=.8
    advance(n,.8)
    assert n.task_phase=='post_lateral_forward'
    assert n.post_lateral_forward_start_yaw==n.latest_yaw
    assert events==[('stop',)]*3


def test_real_gateway_accepts_settled_small_rebound_only_after_target_observed():
    n,events,advance=gateway()
    p=n.post_turn_lateral_policy
    p.step(.1,.181,0.,.04,0.)
    p.step(.2,.179,0.,0.,0.)
    n.latest_position=(0.,-.175)
    n.latest_state_time=.8
    advance(n,.8)
    assert n.task_phase=='post_lateral_forward'
    assert events==[('stop',)]*3


def test_real_gateway_hard_drift_still_wins_after_arrival_latched():
    n,events,advance=gateway()
    n.post_turn_lateral_policy.step(.1,.181,0.,.04,0.)
    n.latest_position=(.051,-.179)
    n.latest_state_time=.8
    advance(n,.8)
    assert events[0][0]=='fault' and 'forward_drift' in events[0][1]
    assert n.task_phase=='post_turn_lateral'


def test_recorded_late_correction_stop_still_has_time_to_confirm_stillness():
    # Regression for the 22:28 run: correction ended at ~5.45s, then the
    # shared 6s clock expired 0.55s into a required >=0.6s settle.
    p=policy()
    ready_to_align(p)
    for i in range(1,107):
        now=.8+i*.05
        yaw=6.-2.9*(i/106.)
        assert p.step(now,.19,math.radians(yaw),.02,.05).stop_reason is None
    for t in [6.15,6.20,6.25]:
        d=p.step(t,.191,math.radians(2.5),.02,.05)
    assert d.phase=='settle_aligned'
    p.step(6.30,.193,math.radians(3.0),.01,.01)
    assert p.step(6.80,.195,math.radians(3.2),.01,.01).phase=='settle_aligned'
    assert p.step(6.90,.195,math.radians(3.2),.01,.01).phase=='done'


@pytest.mark.parametrize('phase',['settle','align'])
def test_target_crossing_during_stop_or_correction_is_not_lost(phase):
    p=policy()
    p.step(.1,.16,math.radians(6.),.03,.05)
    if phase=='align':
        p.step(.2,.16,math.radians(6.),0.,0.)
        p.step(.8,.16,math.radians(6.),0.,0.)
        for t in [.85,.91,.97]:
            p.step(t,.181,math.radians(2.5),.02,.05)
        p.step(1.1,.179,math.radians(3.),0.,0.)
        result=p.step(1.7,.179,math.radians(3.),0.,0.)
    else:
        p.step(.2,.181,math.radians(4.9),0.,0.)
        result=p.step(.8,.179,math.radians(4.9),0.,0.)
    assert result.phase=='done'
