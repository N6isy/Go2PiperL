import copy
import json
import math
from pathlib import Path
import numpy as np
import pytest
from piper_l_task.cube_grasp import cube_from_report,grasp_parameters
from piper_l_task.cube_contact import CubeContactModel,WORLD_CUBE,HELD_CUBE,TABLE
from piper_l_task.full_grasp_offline import build_proposal
from piper_l_task.model import PiperLModel
from piper_l_task.geometry import downward_pose
from piper_l_task.d1_cube_task import D1CubeTask

ROOT=Path(__file__).parents[1]


def scene():
    cube=dict(pose_base=np.eye(4).tolist(),dimensions_m=[.05,.05,.05],
              top_base_m=[0,0,.05],normal=[0,0,1],table_offset_m=0.)
    cube['pose_base'][2][3]=.025
    grasp=downward_pose([0,0,.038],[0,1,0],[0,0,1])
    return cube,grasp


def test_contact_exceptions_are_phase_body_position_and_depth_local():
    cube,tcp=scene();policy=CubeContactModel(cube,tcp)
    p=[0,.025,.045]
    assert policy.expected_contact('close_on_cube',(WORLD_CUBE,'gripper_link2'),p,.001,tcp,.05)
    for phase,pair,point,depth in (
        ('insert_to_side_grasp',(WORLD_CUBE,'gripper_link1'),p,.001),
        ('close_on_cube',(WORLD_CUBE,'wrist_camera_mount'),p,.001),
        ('close_on_cube',(WORLD_CUBE,'link5'),p,.001),
        ('close_on_cube',(WORLD_CUBE,'gripper_link1'),[0,.025,.09],.001),
        ('close_on_cube',(WORLD_CUBE,'gripper_link1'),p,.01),
        ('retreat',(WORLD_CUBE,'gripper_link1'),p,.001)):
        assert not policy.expected_contact(phase,pair,point,depth,tcp,.05)


def test_carried_box_remains_attached_and_table_is_not_globally_ignored():
    cube,tcp=scene();policy=CubeContactModel(cube,tcp)
    lifted=tcp.copy();lifted[2,3]+=.03
    assert policy.separation(policy.object_pose('lift',lifted))==pytest.approx(.03)
    assert policy.expected_contact('lift',(HELD_CUBE,'gripper_link2'),[0,.025,.075],.001,lifted,.05)
    assert policy.expected_contact('lift',(TABLE,HELD_CUBE),[0,0,0],.002,tcp,.05)
    below=tcp.copy();below[2,3]-=.01
    assert not policy.expected_contact('replace',(TABLE,HELD_CUBE),[0,0,0],.002,below,.05)
    assert not policy.expected_contact('lift',(TABLE,'gripper_link1'),[0,0,0],.001,tcp,.05)


@pytest.mark.parametrize('phase',['close_on_cube','open_release'])
def test_expected_one_finger_contact_does_not_require_centred_jaw_gap(phase):
    cube,tcp=scene()
    cube['pose_base'][1][3]=.0012
    policy=CubeContactModel(cube,tcp)
    # Slightly off-centre target: the padded inner face meets one finger
    # before a centred-width equality would hold. D1 touch-link semantics
    # allow this intended contact, not arbitrary contacts at this jaw gap.
    p=[0,.0272,.045]
    assert policy.expected_contact(phase,(WORLD_CUBE,'gripper_link2'),p,.001,tcp,.058)
    assert not policy.expected_contact(phase,(WORLD_CUBE,'link5'),p,.001,tcp,.058)
    assert not policy.expected_contact(phase,(TABLE,'gripper_link1'),p,.001,tcp,.058)
    assert not policy.expected_contact(phase,(WORLD_CUBE,'gripper_link1'),p,.01,tcp,.058)
    assert not policy.expected_contact(phase,(WORLD_CUBE,'gripper_link1'),[0,.05,.045],.001,tcp,.058)
    assert not policy.expected_contact(phase,(WORLD_CUBE,'gripper_link1'),p,.001,tcp,.09)


def test_width_and_insertion_follow_measured_geometry_and_finger_clearance():
    cube,_=scene();tcp=downward_pose([0,0,.14],[0,1,0],[0,0,1])
    smaller=dict(cube,dimensions_m=[.04,.04,.04],top_base_m=[0,0,.04])
    assert grasp_parameters(smaller,tcp)['insertion_m']==pytest.approx(.0208)
    a=grasp_parameters(cube,tcp)
    cube['dimensions_m']=[.06,.06,.06];cube['top_base_m']=[0,0,.06]
    b=grasp_parameters(cube,tcp)
    assert b['opening_m']>a['opening_m']
    assert b['close_target_m']>a['close_target_m']
    assert a['insertion_m']==pytest.approx(.026)
    assert b['insertion_m']==pytest.approx(.0312)
    raised_table=dict(cube,table_offset_m=-.015)
    deeper=grasp_parameters(raised_table,tcp)
    assert deeper['insertion_m']==pytest.approx(.030)
    assert deeper['estimated_min_finger_support_clearance_m']==pytest.approx(.015)


def test_deeper_side_contact_requires_real_finger_clearance():
    cube,_=scene()
    tcp=downward_pose([0,0,.020],[0,1,0],[0,0,1])
    policy=CubeContactModel(cube,tcp)
    point=[0,.025,.025]  # Side surface, TCP is 30mm below the top.
    assert policy.expected_contact('close_on_cube',(WORLD_CUBE,'gripper_link2'),point,.001,tcp,.05)
    raised=dict(cube,table_offset_m=-.006)
    assert not CubeContactModel(raised,tcp).expected_contact(
        'close_on_cube',(WORLD_CUBE,'gripper_link2'),point,.001,tcp,.05)


def test_known_cube_closure_stays48mm_when_visual_outline_is_inflated():
    report=dict(status='GEOMETRY_PROPOSAL_ONLY',target_class='yellow_cube',
        table=dict(normal=[0,0,1],offset_m=0,support_ratio=1.,p95_residual_m=.001),
        object_geometry=dict(surface_center_m=[0,0,.05],axis=[1,0,0],width_m=.05),
        geometry_quality=dict(top_sides_m=[.0614,.058,.0614,.058],known_physical_width_m=.05))
    cube=cube_from_report(report)
    assert cube['dimensions_m'][:2]==[.05,.05]
    assert cube['observed_outline_width_m']==pytest.approx(.0614)
    tcp=downward_pose([0,0,.14],[0,1,0],[0,0,1])
    p=grasp_parameters(cube,tcp)
    assert p['close_target_m']==pytest.approx(.048)
    assert p['width_m']==.05 and p['closure_policy']=='known_physical_width'


@pytest.mark.parametrize('yaw_delta',[-4,0,4])
def test_complete_plan_recomputed_for_different_object_positions(yaw_delta):
    model=PiperLModel(flange_from_tcp=json.loads((ROOT/'config/tcp_nominal_stock.json').read_text())['flange_from_tcp'])
    q=np.radians([95+yaw_delta,115,-99,1,78,98])
    tcp=model.fk(q);n=np.array([0,0,1.]);top=tcp[:3,3]-.085*n
    rotation=tcp[:3,:3].copy();axis=rotation[:,0];axis-=axis.dot(n)*n;axis/=np.linalg.norm(axis)
    pose=np.eye(4);pose[:3,:3]=np.column_stack((axis,np.cross(n,axis),n));pose[:3,3]=top-.025*n
    cube=dict(pose_base=pose.tolist(),dimensions_m=[.05,.05,.05],top_base_m=top.tolist(),normal=n.tolist(),table_offset_m=.05-top[2])
    p=build_proposal(model,q,top,n,cube_width_m=.05,initial_opening_m=.0946,cube=cube)
    assert p['schema_version']==2 and 1<=p['command_count']<=600
    assert p['start_joints_rad']==q.tolist()
    assert p['stages'][0]['target_width_m']==pytest.approx(.0946)
    assert p['cube']['top_base_m']==top.tolist()
    assert p['hardware_execution_permitted'] is False
    assert [s['phase'] for s in p['stages']][5:7]==['lift','replace']


class TaskRig:
    simulation=True
    def __init__(self,errors=(.033,.021,.009,.001),fail_lift=False):
        self.errors=iter(errors);self.t=100.;self.fail_lift=fail_lift;self.moves=[];self.closed=0;self.released=False;self.held=False
    def now(self):return self.t
    def observe(self,stage):
        self.t+=.01;return dict(sample=dict(camera_stamp_s=self.t,joints_rad=[0]*6),
            report=dict(status='GEOMETRY_PROPOSAL_ONLY',target_class='yellow_cube',actual_start_joints_rad=[0]*6))
    def prepare_pick(self,o):return dict(opening_m=.06)
    def execute_checked(self,phase,p):self.moves.append(phase);return dict(measured_endpoint=True)
    def open_checked(self,w):pass
    def plan_finetune(self,o):
        e=next(self.errors);return dict(error_m=e,aligned=e<=.004,correction_distance_m=min(e,.012))
    def confirm_descent_and_escape(self,o):return dict(all_phases_collision_checked=True,object_width_m=.05,opening_m=.06)
    def close_checked(self,w):self.closed+=1;return dict(contact_candidate=True)
    def attach_estimated_object(self,p):pass
    def detach_estimated_object(self,p):pass
    def verify_object_follows(self,p):return not self.fail_lift
    def verify_support(self,p):return True
    def release_checked(self,w):self.released=True
    def fail_hold(self,e):self.held=True


def test_d1_sequence_includes_fresh_loop_before_live_descent():
    rig=TaskRig();r=D1CubeTask(rig).run()
    assert rig.moves.count('FINETUNE_CORRECTION')==3
    assert rig.moves[-4:]==['DESCEND','LIFT','REPLACE','RETREAT']
    assert rig.closed==1 and rig.released and not r['hardware_execution']


def test_finetune_vector_norm_roundoff_is_not_a_real_limit_violation():
    rig=TaskRig();original=rig.plan_finetune
    def rounded(obs):
        result=original(obs)
        if result['correction_distance_m']==.012:result['correction_distance_m']+=2e-18
        return result
    rig.plan_finetune=rounded
    D1CubeTask(rig).run()
    assert rig.moves.count('FINETUNE_CORRECTION')==3


def test_diverging_finetune_does_not_descend_or_close():
    rig=TaskRig(errors=(.02,.03))
    with pytest.raises(RuntimeError,match='diverged'):D1CubeTask(rig).run()
    assert rig.closed==0 and 'DESCEND' not in rig.moves and rig.held


def test_finetune_reobserves_transient_nonprogress_before_moving():
    # First four measurements are from the failed Go2 run. The last two
    # exercise a fresh observation recovering, then reaching alignment.
    rig=TaskRig(errors=(.02154731,.01562313,.00764307,.00898225,.005,.003))
    observe=rig.observe
    def track(stage):
        if stage=='FINETUNE_REOBSERVE':
            assert rig.moves==['MOVE_PREGRASP']+['FINETUNE_CORRECTION']*3
        return observe(stage)
    rig.observe=track
    result=D1CubeTask(rig).run()
    assert result['events'].count('FINETUNE_REOBSERVE')==1
    assert rig.moves.count('FINETUNE_CORRECTION')==4


def test_finetune_still_stops_if_fresh_confirmation_does_not_improve():
    rig=TaskRig(errors=(.02154731,.01562313,.00764307,.00898225,.0088))
    task=D1CubeTask(rig)
    with pytest.raises(RuntimeError,match='not converging'):
        task.run()
    assert task.events.count('FINETUNE_REOBSERVE')==1
    assert rig.moves==['MOVE_PREGRASP']+['FINETUNE_CORRECTION']*3
    assert rig.held and not rig.closed


def test_unverified_payload_is_not_automatically_released():
    rig=TaskRig(fail_lift=True)
    with pytest.raises(RuntimeError,match='payload'):D1CubeTask(rig).run()
    assert rig.held and not rig.released and 'REPLACE' not in rig.moves
