"""Class geometry, dynamic placement, true material contacts and speed bounds."""
import copy
import json
import math
from pathlib import Path
import numpy as np
import pytest
from piper_l_task.object_profiles import profiles
from piper_l_task.object_grasp import body_from_report,parameters
from piper_l_task.object_shapes import components,contains
from piper_l_task.cube_contact import CubeContactModel,TABLE,HELD_CUBE,WORLD_CUBE
from piper_l_task.cube_grasp import CubeGraspParameters
from piper_l_task.geometry import downward_pose
from piper_l_task.full_grasp_offline import build_proposal
from piper_l_task.model import PiperLModel
from piper_l_task.motion_speed import reference,limits
from piper_l_task.trajectory_stream import distance_to_polyline

ROOT=Path(__file__).resolve().parents[1]


def report(target,xy=(0.,.4),yaw=0.):
    p=profiles()[target];h=p['height_m'];axis=[math.cos(yaw),math.sin(yaw),0.]
    top=np.array([*xy,h]);ref=top.copy();quality=dict(body_top_center_m=top.tolist(),insertion_m=min(.025,h-.008) if target=='zucchini' else h/2)
    if target=='bowl':
        ref+=.055*np.array(axis);width=.009
        quality.update(radius_m=.058,insertion_m=.012)
    else:
        width=p['width_m'];quality.update(length_m=p['length_m'],width_m=width)
    return dict(status='GEOMETRY_PROPOSAL_ONLY',target_class=target,
        object_geometry=dict(surface_center_m=ref.tolist(),axis=axis,width_m=width),geometry_quality=quality,
        table=dict(normal=[0,0,1],offset_m=0,support_ratio=.9,p95_residual_m=.001))


@pytest.mark.parametrize('target',['bowl','zucchini'])
@pytest.mark.parametrize('shift',[(0,0),(.03,0),(-.03,0),(0,.03),(0,-.03)])
def test_geometry_moves_with_new_target_without_reusing_history(target,shift):
    a=body_from_report(report(target));b=body_from_report(report(target,xy=(shift[0],.4+shift[1])))
    assert np.array(b['pose_base'])[:3,3]-np.array(a['pose_base'])[:3,3]==pytest.approx([*shift,0])
    assert b['dimensions_m']==a['dimensions_m']
    ref=np.array(b['grasp_reference_base_m']);closing=[1,0,0] if target=='bowl' else [0,1,0]
    tcp=downward_pose(ref+[0,0,.08],closing,[0,0,1]);params=parameters(b,tcp,CubeGraspParameters())
    assert .003<params['width_m']<.08
    assert params['close_target_m']<params['width_m']<params['opening_m']
    assert b['dimensions_m'][2]-params['insertion_m']>=(.008 if target=='zucchini' else .015)
    wrong=tcp.copy();wrong[:3,1]=tcp[:3,0]
    with pytest.raises(ValueError,match='closing direction'):parameters(b,wrong,CubeGraspParameters())


def test_hollow_bowl_keeps_cavity_and_sloped_wall_decomposition():
    b=body_from_report(report('bowl'));parts=components(b,0)
    assert len(parts)==13 and parts[0]['type']=='cylinder'
    assert not contains(b,[0,0,.015],0)  # cavity above bottom
    assert contains(b,[.0485,0,.0265-.05001143/2],.001)
    assert contains(b,[0,0,-.05001143/2+.004],0)
    grasp=downward_pose(np.array(b['grasp_reference_base_m'])-[0,0,.012],[1,0,0],[0,0,1])
    contact=CubeContactModel(b,grasp)
    assert contact.separation(np.array(b['pose_base']))==pytest.approx(0,abs=1e-6)
    moved=grasp.copy();moved[2,3]+=.1
    assert contact.separation(contact.object_pose('lift',moved))==pytest.approx(.1,abs=1e-6)
    assert not contact.expected_contact('lift',(TABLE,'gripper_link1'),[0,0,0],.001,moved,.009)
    assert not contact.expected_contact('close_on_cube',(WORLD_CUBE,'wrist_camera_mount'),[0,0,.04],.001,grasp,.009)


def test_zucchini_uses_ellipsoid_not_cube_or_shrunk_inscribed_mesh():
    b=body_from_report(report('zucchini',yaw=.4));parts=components(b)
    assert parts[0]['type']=='mesh' and len(parts[0]['triangles'])>100
    vertices=np.array(parts[0]['vertices']);r=np.array(b['dimensions_m'])/2+.002
    assert np.allclose(np.max(abs(vertices),axis=0),r/math.cos(math.pi/24))
    assert not contains(b,np.array(b['dimensions_m'])*.49,0)


@pytest.mark.parametrize('phase',['transit','fine','descent','lift','replace'])
def test_normal_reference_stays_on_checked_path_and_respects_velocity_acceleration(phase):
    start=[0.]*6
    goals=[np.radians([a,-a,.25*a,0,0,0]).tolist() for a in (.5,1,2,4,6,8)]
    q,c=reference(start,goals,5,phase);dt=c['period_s'];v=np.diff(np.array([start]+q+[q[-1]]),axis=0)/dt
    acceleration=np.diff(np.vstack([np.zeros(6),v]),axis=0)/dt
    assert np.max(abs(v))<=math.radians(c['rate_deg_s'])+1e-8
    assert np.max(abs(acceleration))<=math.radians(c['accel_deg_s2'])+1e-8
    assert all(distance_to_polyline(x,[start]+goals)<1e-10 for x in q)
    assert q[-1]==pytest.approx(goals[-1])
    if phase=='transit':assert len(q)*dt<8  # legacy 1deg/s needs >=8s


def test_sharp_return_corner_is_preserved_without_global_slow_crawl():
    start=[0]*6;goals=[[math.radians(x),0,0,0,0,0] for x in (1,2,1,0)]
    q,c=reference(start,goals,5)
    assert c['duration_s']<4
    assert max(x[0] for x in q)==pytest.approx(math.radians(2))
    dt=c['period_s'];v=np.diff(np.array([start]+q+[q[-1]]),axis=0)/dt
    assert np.max(abs(np.diff(np.vstack([np.zeros(6),v]),axis=0)/dt))<=math.radians(10)+1e-8


def test_normal_executor_uses_fresh_feedback_and_keeps_fault_guard():
    from test_tabletop_hover import fixture
    rig,policy,plan=fixture();policy.speed_percent=5
    rig.set_speed_percent=lambda value:None if value==5 else (_ for _ in ()).throw(AssertionError(value))
    plan.update(execution_mode='timed_stream',speed_percent=5)
    policy.hover(plan)
    assert rig.events[-1]=='TABLETOP_NO_CONTACT_HOVER_HELD'
    assert len(rig.targets)>10
    rig,policy,plan=fixture();policy.speed_percent=5;rig.no_motion=True
    rig.set_speed_percent=lambda value:None if value==5 else (_ for _ in ()).throw(AssertionError(value))
    plan.update(execution_mode='timed_stream',speed_percent=5)
    with pytest.raises(RuntimeError,match='no encoder progress'):policy.hover(plan)

@pytest.mark.parametrize('target',['bowl','zucchini'])
@pytest.mark.parametrize('yaw_delta',[-4,0,4])
def test_class_descent_is_rebuilt_from_actual_joints_and_current_target(target,yaw_delta):
    model=PiperLModel(flange_from_tcp=json.loads((ROOT/'config/tcp_nominal_stock.json').read_text())['flange_from_tcp'])
    q=np.radians([95+yaw_delta,115,-99,1,78,98]);tcp=model.fk(q);top=tcp[:3,3]-[0,0,.085]
    closing=tcp[:3,1].copy();closing[2]=0;closing/=np.linalg.norm(closing)
    axis=closing if target=='bowl' else np.cross(closing,[0,0,1.])
    yaw=math.atan2(axis[1],axis[0]);r=report(target,yaw=yaw)
    if target=='bowl':
        # Reproduce the accepted hover that was almost 4 mm outside the rim target.
        top-=.00375*axis
    bodytop=top-(.055*axis if target=='bowl' else 0)
    r['geometry_quality']['body_top_center_m']=bodytop.tolist()
    r['object_geometry']['surface_center_m']=top.tolist()
    r['table']['offset_m']=profiles()[target]['height_m']-bodytop[2]
    body=body_from_report(r)
    plan=build_proposal(model,q,top,[0,0,1],cube_width_m=body['contact_width_m'],initial_opening_m=.095,cube=body)
    assert plan['target_class']==target and len(plan['stages'])==9
    assert plan['start_joints_rad']==q.tolist()
    assert plan['stages'][0]['target_width_m']==(.06 if target=='zucchini' else .095)
    assert plan['stages'][4]['target_width_m']==pytest.approx(.006 if target=='zucchini' else 0.)
    if target=='bowl':
        assert plan['grasp_parameters']['insertion_m']==pytest.approx(.024)
        grip=np.array(body['grasp_target_base_m'])
        approach=model.fk(plan['stages'][1]['goal_joints_rad'])[:3,3]
        descent=model.fk(plan['stages'][3]['goal_joints_rad'])[:3,3]
        assert approach[:2]==pytest.approx(grip[:2],abs=.0005)
        assert approach[2]>grip[2]
        assert descent==pytest.approx(grip-[0,0,.024],abs=.0005)
    from tools.audit_full_grasp_artifacts import check_proposal
    assert check_proposal(plan)['arm_command_count']==plan['command_count']
    assert plan['hardware_execution_permitted'] is False


def test_curved_contact_distance_uses_metric_offset_not_ellipsoid_axis_inflation():
    b=body_from_report(report('zucchini'))
    point=np.array([-.01251867,.02134465,.01048092])
    assert not contains(b,point,.004)
    assert contains(b,point,.005)
    assert not contains(b,point,.0005)
    # Cavity and camera/wrist contacts never become target-finger exceptions.
    bowl=body_from_report(report('bowl'))
    assert not contains(bowl,[0,0,.015],.006)


def test_three_class_cli_and_new_speed_default_preserve_same_command_interface():
    import importlib.util
    f=ROOT/'tools/run_desktop_task.py';spec=importlib.util.spec_from_file_location('threeclass_cli',f)
    cli=importlib.util.module_from_spec(spec);spec.loader.exec_module(cli)
    for target in ('yellow_cube','bowl','zucchini'):
        a=cli.parser().parse_args(['run','--object',target,'--sdk-python','sdk','--sdk-site','sdk','--vision-python','vision'])
        assert a.speed_percent==5 and a.object==target
        a=cli.parser().parse_args(['run','--object',target,'--speed-percent','1','--sdk-python','sdk','--sdk-site','sdk','--vision-python','vision'])
        assert a.speed_percent==1
