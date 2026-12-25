import json
from pathlib import Path
import numpy as np
import pytest
from scipy.spatial.transform import Rotation
from piper_l_task.carry_return import vertical_path,assemble,PHASES
from piper_l_task.cube_contact import CubeContactModel,HELD_CUBE,TABLE
from piper_l_task.geometry import downward_pose
from piper_l_task.model import PiperLModel


def test_loaded_vertical_lift_preserves_orientation_and_uses_actual_start():
    model=PiperLModel(flange_from_tcp=json.loads((Path(__file__).parents[1]/'config/tcp_nominal_stock.json').read_text())['flange_from_tcp'])
    q=np.radians([91.851,90.584,-43.708,0,48.785,5.207]);start=model.fk(q)
    points=vertical_path(model,q,[0,0,1],.1)
    t=model.fk(points[-1]);assert t[:3,3]-start[:3,3]==pytest.approx([0,0,.1],abs=.001)
    assert Rotation.from_matrix(start[:3,:3].T@t[:3,:3]).magnitude()<np.radians(1)
    assert len(points)>=50
    # Return and retreat retain the original grasp height, not a deeper one.
    phases=assemble(q,points,[points[-1]],[points[-1]],.0955)
    assert tuple(s['phase'] for s in phases)==PHASES
    assert phases[3]['goal_joints_rad']==list(q)
    assert phases[5]['command_joints_rad']==points
    assert all(s['type']=='ARM_JOINT_PROPOSAL' for s in phases[:4])


def test_carried_contact_remains_rigid_when_wrist_rotates_without_allowing_table_touch():
    pose=np.eye(4);pose[2,3]=.025
    cube=dict(pose_base=pose.tolist(),dimensions_m=[.05]*3,normal=[0,0,1],table_offset_m=0.)
    tcp=downward_pose([0,0,.038],[0,1,0],[0,0,1]);policy=CubeContactModel(cube,tcp)
    p=np.array([0,.025,.045]);turn=np.eye(4);turn[:3,:3]=Rotation.from_euler('x',70,degrees=True).as_matrix();turn[2,3]=.3
    moved=turn@tcp;point=turn[:3,:3]@p+turn[:3,3]
    assert policy.expected_contact('carry',(HELD_CUBE,'gripper_link2'),point,.001,moved,.05)
    assert not policy.expected_contact('carry',(TABLE,'gripper_link1'),point,.001,moved,.05)
    assert not policy.expected_contact('carry',(HELD_CUBE,'wrist_camera_mount'),point,.001,moved,.05)


def test_release_cannot_precede_return_and_mismatched_return_is_rejected():
    with pytest.raises(ValueError,match='same lift'):
        assemble([0]*6,[[.1]*6],[[.2]*6],[[.3]*6],.0955)


def test_fixed_carry_is_identical_for_every_task_and_is_requested_ready_fold():
    from piper_l_task.fixed_carry import goal
    a=goal();b=goal();assert a==b and len(a)==6
    assert b==pytest.approx([0.]*6)
    a[0]=1.
    assert goal()==b
