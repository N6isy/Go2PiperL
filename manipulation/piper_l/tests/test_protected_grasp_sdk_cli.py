"""Exercise the real CLI's effector dispatch with fake CAN and SDK only."""
import importlib.metadata
import json
import sys
import time
from types import SimpleNamespace

from piper_l_task.feedback import GRIPPER_ID, Sample
from piper_l_task.lifecycle import Snapshot
from tools import run_bench_home as cli


def test_protected_cli_preserves_sdk_effector_after_reading_jaw_feedback(monkeypatch,tmp_path):
    # This test replaces every transport with fakes. It must neither contend
    # with nor acquire the real controller's process lock.
    monkeypatch.setattr(cli.fcntl,'flock',lambda *args:None)
    monkeypatch.setattr(cli,'require_motion_latch_clear',lambda path,**kw:None)
    monkeypatch.setattr('piper_l_task.first_contact_session.consume',lambda path:None)
    monkeypatch.setattr('piper_l_task.sdk_geometry.configure_tcp',lambda arm,matrix:[0,0,.1425,0,0,0])
    calls=[]
    jaw=SimpleNamespace(move_gripper_m=lambda **kw:calls.append(kw))
    arm=SimpleNamespace(
        init_effector=lambda name:jaw,connect=lambda:None,disconnect=lambda:None,
        set_joint_limits_enabled=lambda value:None,
        set_auto_set_motion_mode_enabled=lambda value:None,
        get_firmware=lambda **kw:dict(software_version='S-V1.9-1',node_type='Piper_'),
        fk=lambda q:[0,0,.2,0,0,0],
        get_flange2tcp_pose=lambda p:p[:2]+[p[2]+.1425]+p[3:],
        get_tcp2flange_pose=lambda p:p[:2]+[p[2]-.1425]+p[3:],
        has_comm_error=lambda:False)
    monkeypatch.setitem(sys.modules,'can',SimpleNamespace(Bus=object))
    monkeypatch.setitem(sys.modules,'pyAgxArm',SimpleNamespace(
        create_agx_arm_config=lambda **kw:kw,
        AgxArmFactory=SimpleNamespace(create_arm=lambda cfg:arm),
        ArmModel=SimpleNamespace(PIPER_L='piper_l')))
    monkeypatch.setattr(importlib.metadata,'version',lambda name:'1.0.0')
    q=(0.,)*6
    state=Snapshot((time.monotonic(),)*16,q,q,q,(True,)*6,ctrl_mode=1,motion_mode=1)
    store=SimpleNamespace(
        wall_anchor=time.time(),started=time.monotonic(),
        snapshot=lambda:state,
        view=lambda:({GRIPPER_ID:Sample(time.monotonic(),('width',.0946,0.,64),'')},
                     dict(fault=None,missing=[],stale=[])))
    bus=SimpleNamespace(shutdown=lambda:None)
    monkeypatch.setattr(cli,'open_feedback_capture',lambda *a,**kw:(bus,store))
    class Thread:
        def __init__(self,*a,**kw):pass
        def start(self):pass
        def join(self,*a):pass
        def is_alive(self):return False
    monkeypatch.setattr(cli.threading,'Thread',Thread)
    monkeypatch.setattr(cli.time,'sleep',lambda dt:None)
    monkeypatch.setattr('piper_l_task.protected_grasp.verify',lambda *a:dict(
        start_joints_rad=list(q),initial_gripper_width_m=.0946))
    class Protected:
        wrote=False
        phase='test_fake_effector'
        def __init__(self,port,*a,**kw):self.port=port
        def first_contact(self,proposal,read_gripper):
            assert read_gripper().values[1]==.0946
            self.port.move_gripper_m(value=.0946,force=1.)
    monkeypatch.setattr(cli,'BenchProtectedGrasp',Protected)
    output=tmp_path/'run.jsonl'
    monkeypatch.setattr(sys,'argv',['run_bench_home.py','--channel','can0',
        '--stage','protected-first-grasp','--execute',
        '--confirm','SUPERVISED_PROTECTED_PIPER_L_FIRST_GRASP_NO_LIFT',
        '--grasp-proposal','fake','--grasp-collision','fake',
        '--grasp-camera','fake','--protected-hold-log','fake','--output',str(output)])
    assert cli.main()==0
    assert calls==[dict(value=.0946,force=1.)]
    rows=[json.loads(line) for line in output.read_text().splitlines()]
    assert rows[-1]['phase']=='FINISHED_LEFT_ENABLED_NO_DISABLE_OR_RESET'
