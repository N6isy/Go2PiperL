import ast
from dataclasses import replace
from itertools import permutations
import json
import math
from pathlib import Path
from types import SimpleNamespace as NS

import numpy as np
import pytest

from piper_l_task.geometry import downward_pose, point_in_frame, transform, xyz_rpy
from piper_l_task.model import PiperLModel
from piper_l_task.perception import (camera_point_to_base, fit_square_on_plane,
                                     locked_detection)
from piper_l_task.readiness import hardware_blockers
from piper_l_task.strategies import ObjectGeometry, candidates
from piper_l_task.workflow import Feedback, MockBackend, TaskFault, TaskRunner, require_fresh
from piper_l_task.interface_contract import (ordered_joint_feedback, arm_command_payload,
                                           gripper_command_payload, IntegrationOutcome)

ROOT = Path(__file__).parents[1]


def objects():
    return [ObjectGeometry(**obj) for obj in json.loads((ROOT/"examples/three_objects.json").read_text())["discovery_order"]]


@pytest.fixture
def model():
    return PiperLModel(flange_from_tcp=xyz_rpy([0, 0, .20], [0, 0, 0]))


def test_official_model_is_piper_l_not_d1_or_generic_piper(model):
    assert model.names == tuple(f"joint{i}" for i in range(1, 7))
    assert model.lower[1] == 0.
    assert model.upper[2] == 0.
    np.testing.assert_allclose(np.degrees(model.upper), [150, 180, 0, 127, 89.5, 170], atol=.001)


@pytest.mark.parametrize('q', [[0]*5, [math.nan]*6, [math.inf]*6,
                              [0,-1.54,1.55,0,0,0], [0,0,0,0,0,4.]])
def test_model_rejects_invalid_and_d1_states(model, q):
    with pytest.raises(ValueError):
        model.fk(q)


def test_tcp_requires_explicit_new_arm_transform():
    with pytest.raises(ValueError, match='no inherited D1'):
        PiperLModel()


def test_fk_ik_roundtrip_is_not_reported_as_collision_checked(model):
    q = np.radians([15,60,-80,20,30,-15])
    goal = model.fk(q)
    result = model.ik(goal, q+np.radians([1,-1,1,-1,1,-1]), attempts=2)
    assert result.position_error_m < .002
    assert result.rotation_error_rad < np.deg2rad(1)
    assert result.collision_checked is False
    np.testing.assert_allclose(model.fk(result.joints_rad), goal, atol=.002)


def test_unreachable_target_does_not_clip_into_workspace(model):
    pose=np.eye(4);pose[:3,3]=[10,10,10]
    with pytest.raises(ValueError, match='reposition'):
        model.ik(pose, [0,1,-1,0,0,0], attempts=1)


@pytest.mark.parametrize('bad',[np.zeros((4,4)),np.diag([-1,1,1,1]),np.eye(3),[[math.nan]*4]*4])
def test_reflection_and_invalid_extrinsics_are_rejected(bad):
    with pytest.raises(ValueError):
        transform(bad)


def test_camera_requires_new_hand_eye_not_old_d1_guess():
    with pytest.raises(ValueError, match='hand-eye'):
        camera_point_to_base([0,0,1], None)
    t=xyz_rpy([.1,.2,.3],[0,0,np.pi/2])
    np.testing.assert_allclose(camera_point_to_base([1,0,0],t), [.1,1.2,.3], atol=1e-8)


@pytest.mark.parametrize('obj',objects())
def test_class_strategies_keep_gripper_down_and_pregrasp_before_grasp(obj):
    result=candidates(obj,obj.class_name)
    assert len(result)=={'yellow_cube':4,'zucchini':2,'bowl':8}[obj.class_name]
    for candidate in result:
        np.testing.assert_allclose(candidate.grasp[:3,2],[0,0,-1])
        assert candidate.pregrasp[2,3] > candidate.grasp[2,3]
        assert candidate.lift[2,3] > candidate.grasp[2,3]
        assert 0 < candidate.opening_m <= .10
        assert candidate.frame=='piper_l_base'
        transform(candidate.grasp)


def test_zucchini_closing_is_perpendicular_not_along_long_axis():
    obj=objects()[0]
    for c in candidates(obj,'zucchini'):
        assert abs(np.dot(c.grasp[:3,1],obj.axis)) < 1e-8


@pytest.mark.parametrize('bad',[
    {'depth_verified':False},{'frame':'base_link'}, {'width_m':math.nan},
    {'width_m':.2},{'axis':(0,0,0)}])
def test_bad_geometry_not_sent_to_candidate_planner(bad):
    obj=replace(objects()[-1],**bad)
    with pytest.raises(ValueError):candidates(obj,obj.class_name)


def test_selected_a_never_falls_back_to_b():
    with pytest.raises(ValueError,match='class lock'):
        candidates(objects()[0],'yellow_cube')
    mask=np.ones((20,20),dtype=bool)
    bowl=NS(class_name='bowl',accepted=True,status='depth_verified',confidence=.99,
            position_camera_m=[0,0,.4],mask=mask)
    cube=NS(class_name='yellow_cube',accepted=True,status='depth_verified',confidence=.7,
            position_camera_m=[0,0,.4],mask=mask)
    assert locked_detection([bowl,cube],'yellow_cube',(10,10),[0,0,.4],frame_age_s=.1) is cube
    with pytest.raises(ValueError,match='locked class'):
        locked_detection([bowl],'yellow_cube',(10,10),[0,0,.4],frame_age_s=.1)


@pytest.mark.parametrize('age',[.6,-.01,math.inf,math.nan])
def test_perception_staleness_refuses_motion_geometry(age):
    with pytest.raises(ValueError):locked_detection([],'bowl',(0,0),[0,0,.4],frame_age_s=age)


def test_existing_square_geometry_is_reused_without_driver_import():
    points=np.array([[x,y,.1] for x in np.linspace(-.025,.025,10)
                     for y in np.linspace(-.025,.025,10)])
    center,edge,corners=fit_square_on_plane(points,[0,0,1])
    np.testing.assert_allclose(center,[0,0,.1],atol=1e-6)
    assert abs(np.linalg.norm(edge)-1)<1e-6 and corners.shape==(4,3)


@pytest.mark.parametrize('order',list(permutations(range(3))))
def test_three_cycles_follow_discovery_order_not_fixed_class_order(order):
    backend=MockBackend();runner=TaskRunner(backend);obs=objects()
    selected=[obs[i] for i in order]
    report=runner.three_cycles(selected,np.eye(4))
    assert report['completed']==[o.class_name for o in selected]
    assert report['final_stop']=='basket'
    assert all(r['real_pickup_claimed'] is False for r in report['cycles'])
    assert backend.events[-1][0]=='stow'
    assert sum(e[0]=='patrol_next' for e in backend.events)==2


@pytest.mark.parametrize('miss',['yellow_cube','zucchini','bowl'])
def test_empty_grasp_still_carries_returns_and_drops_without_claiming_payload(miss):
    backend=MockBackend(miss_class=miss)
    report=TaskRunner(backend).three_cycles(objects(),np.eye(4))
    cycle=next(c for c in report['cycles'] if c['class_name']==miss)
    assert cycle['outcome']=='simulated_safe_empty_fallback'
    assert len(report['completed'])==3


@pytest.mark.parametrize('phase',['plan','pregrasp','descend','lift','carry',
                                 'release_approach','stow','gripper','stand_return_dock'])
def test_execution_faults_are_not_grasp_misses_or_automatic_retries(phase):
    backend=MockBackend(fault_phase=phase);runner=TaskRunner(backend)
    with pytest.raises(TaskFault):runner.three_cycles(objects(),np.eye(4))
    assert backend.events[-1][0]=='stop'
    assert runner.completed==[]
    assert sum(e[0]=='mock_plan_chain' for e in backend.events)==1


@pytest.mark.parametrize('feedback',[
    Feedback(1,0.,1.),Feedback(1,1.,0.),Feedback(1,2.,1.),
    Feedback(1,1.,2.),Feedback(0,1.,1.),Feedback(1,math.nan,1.),
    Feedback(1,1.,1.,arm_fault=True)])
def test_republished_fresh_stamp_is_not_fresh_source_feedback(feedback):
    with pytest.raises(TaskFault):require_fresh(feedback,1.,previous_sequence=0)


def test_actual_fresh_unchanged_angles_are_allowed():
    require_fresh(Feedback(2,1.,1.),1.1,previous_sequence=1)


def test_hardware_cannot_be_enabled_by_only_flipping_config_flag():
    config=json.loads((ROOT/'config/task.json').read_text())
    assert len(hardware_blockers(config))>5
    config['allow_hardware_execution']=True
    assert any('no commissioned real executor' in b for b in hardware_blockers(config))
    with pytest.raises(TaskFault,match='not commissioned'):
        TaskRunner(NS(simulation=False))


def test_no_hardware_publish_enable_or_home_path_in_offline_clients():
    source=(ROOT/'piper_l_task/ros_plan_only.py').read_text()
    assert 'goal.planning_options.plan_only = True' in source
    tree=ast.parse(source)
    names=[n.attr for n in ast.walk(tree) if isinstance(n,ast.Attribute)]
    assert 'create_publisher' not in names
    service_calls=[n for n in ast.walk(tree) if isinstance(n,ast.Call)
                   and isinstance(n.func,ast.Attribute) and n.func.attr=='create_client']
    assert {n.args[1].value for n in service_calls}=={
        '/piper_l/compute_cartesian_path','/piper_l/check_state_validity',
        '/piper_l/apply_planning_scene','/piper_l/move_group/get_parameters'}
    launcher=(ROOT/'run_moveit_offline.sh').read_text()
    assert 'OFFLINE_ROS_DOMAIN="51"' in launcher
    scene=(ROOT/'offline_moveit.launch.py').read_text()
    assert '"allow_trajectory_execution": False' in scene


def test_real_readiness_blocks_missing_transforms_and_named_poses():
    config=json.loads((ROOT/'config/task.json').read_text())
    blockers=hardware_blockers(config)
    for name in ('go2_from_arm','flange_from_tcp','flange_from_camera_optical',
                 'carry_joints_rad','stowed_joints_rad','observe_joints_rad'):
        assert any(name in b for b in blockers)


def test_official_driver_mapping_uses_full_gripper_gap_not_half_width():
    payload=gripper_command_payload(.08,1.)
    assert payload['position']==[.08] and payload['name']==['gripper']
    assert payload['published'] is False


@pytest.mark.parametrize('opening,effort',[(.11,1.),(-.01,1.),(.08,0.),(.08,11.),(math.nan,1.)])
def test_bad_gripper_commands_rejected(opening,effort):
    with pytest.raises(ValueError):gripper_command_payload(opening,effort)


def test_joint_names_reordered_explicitly_no_d1_offset_guess():
    q=[.1,1.,-1.,.2,.1,.3]; names=[f'joint{i}' for i in range(1,7)]
    assert ordered_joint_feedback(names[::-1],q[::-1])==q
    assert arm_command_payload(q)['published'] is False
    with pytest.raises(ValueError):ordered_joint_feedback(['Joint'+str(i) for i in range(6)],q)
    with pytest.raises(ValueError):ordered_joint_feedback(names+[names[0]],q+[0.])


@pytest.mark.parametrize('payload',['held','empty','unknown'])
def test_mock_results_never_authorize_real_go2_motion(payload):
    assert IntegrationOutcome('bowl',True,payload,True).real_transport_ready() is False
    assert IntegrationOutcome('bowl',True,payload,False).real_transport_ready()==(payload!='unknown')
    assert IntegrationOutcome('bowl',True,payload,False,True).real_transport_ready() is False


def test_official_models_are_pinned_with_checksums_and_license():
    import hashlib
    manifest=json.loads((ROOT/'vendor/SOURCES.json').read_text())
    for name,expected in manifest['sha256'].items():
        assert hashlib.sha256((ROOT/'vendor'/name).read_bytes()).hexdigest()==expected
    for name in manifest['licenses']:assert (ROOT/'vendor'/name).is_file()


def test_all_pickup_requests_preserve_cartesian_descent_and_plan_return():
    from piper_l_task.offline_scene import pickup_request
    for obj in objects():
        request=pickup_request(obj)
        assert request['return_to_start'] is True
        assert [p['cartesian'] for p in request['waypoints']]==[False,True,True]
    source=(ROOT/'piper_l_task/ros_plan_only.py').read_text()
    assert 'path.avoid_collisions = True' in source
    assert 'result.fraction < .999' in source
