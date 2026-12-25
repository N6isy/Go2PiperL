import math
import ast
from pathlib import Path
from types import SimpleNamespace as NS

import pytest

from integration.d1_fixed_wrist_demo import (gesture_target, gesture_sequence, interpolation,
                                            demo_fold_target, fold_ready, validate_joint_bounds,
                                            shoulder_recovery_target, check_shoulder_recovery,
                                            base_yaw_probe_target, base_yaw_probe_sequence,
                                            base_yaw_return_target, check_compact_base_envelope)
from integration.three_object_mission import MissionLedger, atomic_json, run_mission

ROOT = Path(__file__).resolve().parents[1]


@pytest.mark.parametrize('fixed,left,right,expected',[
    (True,1.,2.,'right'), (False,1.,2.,'left'),
    (True,.05,2.,None), (True,1.,.05,'right'), (False,.05,2.,'left')])
def test_ground_facing_turn_choice_keeps_target_right_and_does_not_bypass_clearance(fixed,left,right,expected):
    tree=ast.parse((ROOT/'go2_sport_task_gateway.py').read_text())
    method=next(n for n in ast.walk(tree) if isinstance(n,ast.FunctionDef) and n.name=='_begin_post_center_task')
    # Exercise actual gateway preflight and selection, stopping before arm-state
    # handoff; no ROS or actuator code is imported/executed by this test.
    cut=next(i for i,n in enumerate(method.body) if isinstance(n,ast.If)
             and 'self.count_publishers' in ast.unparse(n.test))
    method.body=method.body[:cut]
    scope={}; exec(compile(ast.Module(body=[method],type_ignores=[]),'<gateway>','exec'),scope)
    stops=[]
    node=NS(args=NS(fixed_wrist_demo=fixed,turn_clearance_max_age=1.,lidar_max_age=1.,
                    post_center_turn_degrees=97.,minimum_visible_turn_clearance=.5,
                    minimum_lidar_sweep_clearance=.2),
            latest_position=(0.,0.),latest_yaw=0.,latest_clearance_time=1.,
            latest_visible_clearance=(left,right),latest_lidar_time=1.,
            latest_lidar_frame='odom',_latch_stop=stops.append,
            _lidar_sweep_clearance=lambda sign,angle:left if sign>0 else right)
    scope['_begin_post_center_task'](node,1.1)
    if expected is None:
        assert stops==['fixed_wrist_ground_facing_requires_clear_left_turn']
        assert not hasattr(node,'target_side_after_turn')
    else:
        assert not stops and node.target_side_after_turn==expected
        assert node.side_turn_sign==(1. if expected=='right' else -1.)


@pytest.mark.parametrize('side',['right','left'])
def test_integrated_pickup_explicitly_uses_accepted_ground_profile_only_on_right(side):
    tree=ast.parse((ROOT/'go2_sport_task_gateway.py').read_text())
    method=next(n for n in ast.walk(tree) if isinstance(n,ast.FunctionDef) and n.name=='_advance_task')
    calls=[];stops=[]
    scope={'subprocess':NS(Popen=lambda args,**kw:calls.append(args) or NS()),
           'Path':Path,'__file__':str(ROOT/'go2_sport_task_gateway.py')}
    exec(compile(ast.Module(body=[method],type_ignores=[]),'<gateway>','exec'),scope)
    node=NS(task_phase='lying_down',task_phase_started=0.,target_side_after_turn=side,
            args=NS(base_only_fixed_arm=True,lying_hold_seconds=5.,fixed_wrist_demo=True,lie_transition_time=2.),
            _latch_stop=stops.append,get_logger=lambda:NS(warn=lambda *a:None))
    scope['_advance_task'](node,3.)
    if side=='left':
        assert not calls and stops==['fixed_wrist_ground_facing_target_not_on_right']
    else:
        assert not stops and node.task_phase=='fixed_wrist_gesture'
        assert calls[0][2:]==['--gesture','right','--side-reach-profile','ground-facing',
                             '--execute','--confirm','FIXED_WRIST_EMPTY_DEMO']


@pytest.mark.parametrize('side,angle',[('left',-25.),('right',25.)])
def test_compact_side_candidate_limits_base_but_keeps_visible_pitch_motion(side,angle):
    current=[math.radians(v) for v in (1.5,-87.4,86.1,.1,6.5,5.)]
    stages=gesture_sequence(current,side,side_reach_profile='compact')
    assert len(stages)==3
    for _,q in stages:
        assert q[0]==pytest.approx(math.radians(angle))
        assert q[5]==current[5]
        check_compact_base_envelope(q)
    assert len({q[4] for _,q in stages})==3
    assert abs(gesture_target(current,side)[0])==pytest.approx(math.radians(60.))


@pytest.mark.parametrize('angle',[30.1,-30.1,60.,math.nan,math.inf])
def test_compact_route_rejects_base_detours_and_nonfinite_feedback(angle):
    with pytest.raises(ValueError):
        check_compact_base_envelope([math.radians(angle),0.,0.,0.,0.,0.])


def test_compact_profile_is_explicit_and_side_only():
    with pytest.raises(ValueError):
        gesture_sequence([0.]*6,'front',side_reach_profile='compact')
    with pytest.raises(ValueError):
        gesture_target([0.]*6,'left',side_reach_profile='unknown')


def test_base_probe_only_adds_ten_degrees_to_measured_base_and_does_not_mutate_start():
    current=[math.radians(x) for x in (1.8,-86.1,85.1,.3,6.1,2.7)]
    saved=list(current)
    target=base_yaw_probe_target(current)
    assert current==saved
    assert target[0]-current[0]==pytest.approx(math.radians(10.))
    assert target[1:]==current[1:]


@pytest.mark.parametrize('current',[[0.]*5,[0.]*7,[math.nan]*6,[math.inf]*6])
def test_base_probe_rejects_invalid_start(current):
    with pytest.raises(ValueError):
        base_yaw_probe_target(current)


def test_explicit_base_diagnostic_is_stepwise_and_preserves_all_other_targets():
    current=[math.radians(x) for x in (.4,-86.7,85.5,-.1,5.5,2.9)]
    stages=base_yaw_probe_sequence(current,60.)
    previous=current
    assert len(stages)==6 and stages[-1][1][0]==pytest.approx(math.radians(60.))
    for _,target in stages:
        assert 0 < target[0]-previous[0] <= math.radians(10.)+1e-12
        assert target[1:]==current[1:]
        previous=target


@pytest.mark.parametrize('endpoint',[math.nan, math.inf,0.,-10.,60.1])
def test_explicit_base_diagnostic_cannot_expand_beyond_original_sixty_degree_goal(endpoint):
    with pytest.raises(ValueError):
        base_yaw_probe_sequence([0.]*6,endpoint)


def test_base_only_return_does_not_canonicalize_other_joint_targets():
    current=[math.radians(x) for x in (34.4,-87.4,85.8,.1,6.2,5.1)]
    target=base_yaw_return_target(current)
    assert target[0]==0 and target[1:]==current[1:]
    assert current[0]==math.radians(34.4)
    route=interpolation(current,target,step=math.radians(10.))
    assert all(0 < a[0]-b[0] <= math.radians(10.) for a,b in zip(route,route[1:]))
    source=(ROOT/'d1_fixed_wrist_demo.py').read_text()
    assert 'inward=[] if args.base_yaw_return_zero else planned_route(target,folded)' in source


@pytest.mark.parametrize('current',[
    [math.radians(-1.),-1.5,1.5,0.,0.,0.],
    [math.radians(61.),-1.5,1.5,0.,0.,0.],
    [math.radians(34.),0.,0.,0.,0.,0.],
    [math.nan]*6,
    [0.]*5])
def test_base_only_return_refuses_invalid_or_unfolded_start(current):
    with pytest.raises(ValueError):base_yaw_return_target(current)


def test_base_probe_has_explicit_mode_collision_only_chord_and_slow_motion():
    source=(ROOT/'d1_fixed_wrist_demo.py').read_text()
    assert "if args.base_yaw_probe and (args.check_only or args.prepare_only" in source
    assert "folded=list(current)" in source
    assert "base probe direct chord collides; no detour permitted" in source
    assert "send_segment(q,5. if base_motion else 15.)" in source
    assert "base probe other joint changed; no automatic return/retry" in source


def test_preparation_preserves_current_fixed_angle_and_adjusts_pitch():
    current=[math.radians(x) for x in (-3.,-88.,86.1,1.9,15.1,1.9)]
    target=demo_fold_target(current)
    assert target[5]==current[5]
    assert math.degrees(target[4])==pytest.approx(5.)
    source=(ROOT/'d1_fixed_wrist_demo.py').read_text()
    assert "default=None" in source
    assert "elif not args.prepare_only and not fold_ready(current):" in source
    assert "stages=[] if args.prepare_only" in source
    assert 'validate_joint_bounds(current, limits)' in source


def test_out_of_limit_shoulder_is_not_clamped_or_silently_permitted():
    limits=[(-math.pi,math.pi)]*6
    limits[1]=(math.radians(-89.),math.radians(92.8))
    current=[math.radians(x) for x in (-3.,-91.,86.1,1.9,15.1,1.9)]
    with pytest.raises(ValueError,match='Joint1=.*automatic out-of-limit recovery is not validated'):
        validate_joint_bounds(current,limits)
    assert math.degrees(current[1])==pytest.approx(-91.)
    validate_joint_bounds(demo_fold_target(current),limits)


def test_preparation_wrapper_is_plan_only_without_execution_flag():
    source=(ROOT/'run_fixed_wrist_prepare.sh').read_text()
    assert '--prepare-only' in source
    assert '--execute' not in source


def demo_result(name):
    return dict(class_name=name, pickup_outcome='simulated_fixed_wrist', return_complete=True,
                dock_complete=True, drop_simulated=True, pickup_gesture_verified=True,
                drop_gesture_verified=True, empty_fold_verified=True,
                gripper_actions_sent=False, arm_commands_sent=True)


@pytest.mark.parametrize('side', ['front', 'left', 'right'])
def test_all_native_targets_keep_wrist_exactly(side):
    current = [0., -1.54, 1.55, 0., 0., -.00349]
    target = gesture_target(current, side)
    assert target[5] == current[5]
    path = interpolation(current, target)
    assert all(q[5] == current[5] for q in path)
    assert all(max(abs(a-b) for a,b in zip(x,y)) <= math.radians(1.)+1e-12
               for x,y in zip(path,path[1:]))


def test_gesture_is_not_true_grasp():
    source = (ROOT/'d1_fixed_wrist_demo.py').read_text()
    assert 'PickObject' not in source and 'DropObject' not in source
    assert 'GripperCommand' not in source
    assert 'goal.planning_options.plan_only=True' in source
    assert 'q[5]=locked' in source
    assert "if not args.execute:" in source
    assert "if args.execute and (args.confirm != 'FIXED_WRIST_EMPTY_DEMO'" in source


@pytest.mark.parametrize('side', ['front','left','right'])
def test_only_axial_wrist_is_locked_across_visible_gesture_stages(side):
    current=[0.,-1.54,1.55,0.,0.,-.005]
    stages=gesture_sequence(current,side)
    assert [label for label,_ in stages]==(['reach','wrist_pitch','lift','forward_extend']
                                         if side=='front' else ['reach','wrist_pitch','lift'])
    assert all(q[5]==current[5] for _,q in stages)
    assert [round(math.degrees(q[4])) for _,q in stages]==([15,35,10,10] if side=='front' else [15,35,10])
    assert len({q[3] for _,q in stages})>=3
    for joint in (1,2,3,4):
        assert len({q[joint] for _,q in stages})>1


def test_farther_front_candidate_preserves_fixed_roll():
    current=[0.,-1.54,1.55,0.,0.,math.radians(1.2)]
    label, target=gesture_sequence(current,'front')[-1]
    assert label=='forward_extend'
    assert target[:5]==[math.radians(v) for v in (0.,25.,-15.,0.,10.)]
    assert target[5]==current[5]


@pytest.mark.parametrize('angle', [2.5, -3., 10.])
def test_mechanically_fixed_roll_is_not_required_to_equal_zero(angle):
    current=[0.,-1.54,1.55,0.,0.,math.radians(angle)]
    assert demo_fold_target(current)[5]==current[5]
    for side in ('front','left','right'):
        assert all(q[5]==current[5] for _,q in gesture_sequence(current,side))
    source=(ROOT/'d1_fixed_wrist_demo.py').read_text()
    assert 'abs(math.degrees(q[5])) > 2' not in source
    assert 'abs(args.wrist_degrees) > 2' not in source
    assert 'validate_joint_bounds(current, limits)' in source
    assert 'fixed wrist feedback changed' in source


def recovery_case():
    current=[math.radians(v) for v in (-.2,-90.3,90.2,.7,7.8,2.5)]
    limits=[(-math.pi,math.pi)]*6
    limits[1]=(math.radians(-89.),math.radians(92.8))
    return current,limits


def test_micro_recovery_moves_only_shoulder_then_returns_inside_bounds():
    current,limits=recovery_case()
    target=shoulder_recovery_target(current,limits)
    assert math.degrees(target[1])==pytest.approx(-87.5)
    assert all(target[i]==current[i] for i in (0,2,3,4,5))
    with pytest.raises(ValueError): validate_joint_bounds(current,limits)
    validate_joint_bounds(target,limits)
    assert shoulder_recovery_target(target,limits) is None
    samples=[]
    check_shoulder_recovery(current,target,limits,lambda q:samples.append(q) or True)
    assert samples[0]==current and samples[-1]==pytest.approx(target)
    assert len(samples)>=29
    assert all(q[5]==current[5] for q in samples)
    assert all(max(abs(a-b) for a,b in zip(x,y))<=math.radians(.1)+1e-12
               for x,y in zip(samples,samples[1:]))


@pytest.mark.parametrize('joint,value',[(1,-91.1),(1,93.),(0,30.),(2,50.),(3,30.),(4,30.),(5,200.)])
def test_micro_recovery_rejects_large_or_unrelated_faults(joint,value):
    current,limits=recovery_case();current[joint]=math.radians(value)
    with pytest.raises(ValueError): shoulder_recovery_target(current,limits)


@pytest.mark.parametrize('blocked_index',[0,10,28])
def test_collision_at_actual_start_middle_or_endpoint_blocks_micro_recovery(blocked_index):
    current,limits=recovery_case();target=shoulder_recovery_target(current,limits)
    seen=[]
    def valid(q):
        seen.append(q)
        return len(seen)-1!=blocked_index
    with pytest.raises(RuntimeError,match='no command issued'):
        check_shoulder_recovery(current,target,limits,valid)


def test_recovery_plan_precedes_micro_command_and_feedback_gates_fold():
    source=(ROOT/'d1_fixed_wrist_demo.py').read_text()
    assert source.index('inward=[]')<source.index('send_segment(actual_target,5.)')
    assert source.index("if not args.execute:")<source.index('send_segment(actual_target,5.)')
    assert source.index('SHOULDER MICRO-RECOVERY VERIFIED')<source.index('for label,route in outbound:')
    assert 'if args.prepare_only else None' in source
    script=(ROOT/'run_integrated_real_task.sh').read_text()
    assert '"${4:-}" == "--fixed-wrist-demo"' in script
    assert '"${5:-}" == "--plan-only"' in script


def test_three_empty_demo_cycles_keep_explicit_mode(tmp_path):
    class Fake:
        directory = ROOT
        output = tmp_path
        names = iter(['zucchini', 'bowl', 'yellow_cube'])
        def ensure_localization(self): pass
        def run(self,args):
            assert '--fixed-wrist-demo' in args
            assert '--base-only-fixed-arm' not in args
            if '--discover-mission-target' in args:
                atomic_json(Path(args[args.index('--watch-result-file')+1]),
                            dict(class_name=next(self.names), motion_output=False, confirmed_frames=3))
            else:
                atomic_json(Path(args[args.index('--result-file')+1]),
                            demo_result(args[args.index('--target-class')+1]))
    ledger = MissionLedger(tmp_path/'state.json', fixed_wrist_demo=True)
    run_mission(Fake(),ledger)
    assert ledger.state['mode']=='fixed_wrist_empty_demo'
    assert len(ledger.state['completed'])==3


@pytest.mark.parametrize('key,value', [('gripper_actions_sent',True),
                                      ('pickup_gesture_verified',False),
                                      ('drop_gesture_verified',False), ('pickup_outcome','held')])
def test_demo_cannot_claim_real_grasp_or_skip_verified_fold(tmp_path,key,value):
    ledger=MissionLedger(tmp_path/'state.json', fixed_wrist_demo=True)
    ledger.select('bowl')
    result=demo_result('bowl'); result[key]=value
    with pytest.raises(ValueError): ledger.complete(result)


def test_normal_mode_does_not_accept_demo(tmp_path):
    ledger=MissionLedger(tmp_path/'state.json'); ledger.select('bowl')
    with pytest.raises(ValueError): ledger.complete(demo_result('bowl'))


def test_fold_target_has_margin_and_never_changes_wrist():
    start=[0.,-1.54,1.55,0.,0.,-.00349]
    folded=demo_fold_target(start)
    assert folded[5]==start[5]
    assert folded[:5]==[math.radians(v) for v in (0.,-86.5,85.,0.,5.)]
    assert fold_ready(start) and fold_ready(folded)
    assert fold_ready([math.radians(v) for v in (.5,-89.,85.7,-.1,1.5,-.3)])
    assert not fold_ready(gesture_target(start,'front'))
    source=(ROOT/'d1_fixed_wrist_demo.py').read_text()
    assert 'planned_route(target,folded)' in source
    assert 'zip(live,folded)' in source


@pytest.mark.parametrize('return_code', [None, 1, 0])
def test_go2_stands_only_after_successful_gesture(return_code):
    tree=ast.parse((ROOT/'go2_sport_task_gateway.py').read_text())
    method=next(n for n in ast.walk(tree) if isinstance(n,ast.FunctionDef) and n.name=='_advance_task')
    scope={'STANDUP_API_ID':1004}
    exec(compile(ast.Module(body=[method],type_ignores=[]),'<gateway>','exec'),scope)
    emitted=[]; stopped=[]
    node=NS(task_phase='fixed_wrist_gesture', fixed_wrist_worker=NS(poll=lambda:return_code),
            _publish_posture=emitted.append,_latch_stop=stopped.append,
            get_logger=lambda:NS(warn=lambda *a:None))
    scope['_advance_task'](node,10.)
    assert emitted==([1004] if return_code==0 else [])
    assert bool(stopped)==(return_code==1)
