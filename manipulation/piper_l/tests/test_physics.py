"""Run with the existing MuJoCo Python environment; no ROS/CAN required."""
from pathlib import Path
import ast
import sys
from itertools import permutations

import numpy as np
import pytest

mujoco=pytest.importorskip('mujoco',reason='optional MuJoCo physics environment required')
ROOT=Path(__file__).parents[1]
sys.path.insert(0,str(ROOT.parent/'simulation/d1_mujoco_sim/src'))
from piper_l_task.physics_model import build_physics_model,initialize,config,ARM_NAMES,FINGERS
from piper_l_task.physics_demo import PhysicsTask


@pytest.fixture(scope='module')
def model():return build_physics_model()


def test_go2_down_is_fixed_and_new_arm_is_child_of_its_mount(model):
    data=initialize(model)
    body=model.body('go2_down_fixed')
    assert body.dofnum[0]==0
    np.testing.assert_allclose(data.xpos[body.id],[0,0,.166287],atol=1e-8)
    np.testing.assert_allclose(data.xpos[model.body('base_link').id],[.03,0,.271287],atol=1e-8)
    assert config()['mount_is_measured'] is False


def test_no_object_weld_or_massless_virtual_gripper_actuator(model):
    assert model.neq==0
    assert model.nu==8
    assert model.nq==29
    for name in ARM_NAMES+FINGERS:assert model.actuator(name+'_servo').id>=0
    assert mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_JOINT,'gripper')==-1


def test_initial_model_has_no_arm_platform_interpenetration(model):
    task=PhysicsTask(model,initialize(model),config())
    assert task.bad_contacts(task.data)==[]
    task.step(.2)
    assert np.isfinite(task.data.qpos).all()


def test_simulation_has_camera_and_tcp_but_no_d1_hand_eye_copy(model):
    assert model.camera('wrist_preview').id>=0
    assert model.site('task_tcp').id>=0
    assert config()['camera_mount_is_measured'] is False
    assert config()['tcp_flange_z_m']==.1425


def test_inverse_kinematics_uses_scratch_data_not_teleporting_physics(model):
    task=PhysicsTask(model,initialize(model),config())
    before=task.data.qpos.copy()
    q=task.solve([.30,-.30,.13],np.diag([-1.,1.,-1.]),task.q())
    np.testing.assert_array_equal(task.data.qpos,before)
    task.update_planning(q)
    assert np.linalg.norm(task.planning.site_xpos[task.site]-[.30,-.30,.13])<.0015


@pytest.mark.parametrize('order', list(permutations(('yellow_cube','zucchini','bowl'))))
def test_three_physical_pick_and_drop_cycles_without_object_attachments(model, order):
    task=PhysicsTask(model,initialize(model),config())
    task.step(1.)
    for name in order:
        result=task.cycle(name)
        assert result['physical_lift_verified'] is True
        assert result['object_in_bin'] is True
        assert result['object_attachment_or_weld_used'] is False
    assert model.neq==0


def test_physics_modules_do_not_import_robot_middleware():
    forbidden={'rclpy','socket','cyclonedds','piper_sdk','pyAgxArm','serial'}
    for name in ('physics_model.py','physics_demo.py'):
        tree=ast.parse((ROOT/'piper_l_task'/name).read_text())
        for node in ast.walk(tree):
            if isinstance(node,ast.Import):
                assert not any(a.name.split('.')[0] in forbidden for a in node.names)
            if isinstance(node,ast.ImportFrom):
                assert (node.module or '').split('.')[0] not in forbidden
