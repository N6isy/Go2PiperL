import copy
import math
import pytest
from piper_l_task.side_observation import folded_path,SHORT_OPERATION
from piper_l_task.sdk_native_short import requests,validate,run


def plan():
    start=[0.]*6
    p=dict(purpose='TRAJECTORY_STREAM_SHORT_COMMISSIONING',operation=SHORT_OPERATION,
        execution_mode='timed_stream',start_joints_rad=start,
        command_joints_rad=folded_path(start,'left',short=True),commissioning_backend='sdk_native_short')
    p['native_short_requests']=requests(p);return p


def test_only_two_native_targets_represent_the_checked_out_and_back():
    p=plan();a,b=validate(p)
    assert a['api']==b['api']=='move_j'
    assert list(map(math.degrees,a['target']))==pytest.approx([0,2,-2,0,1,0])
    assert b['target']==[0.]*6
    assert a['goal_joints_rad']==b['start_joints_rad']


def test_changed_native_target_or_expanded_test_cannot_be_authorized():
    p=plan();p['native_short_requests'][0]['target'][1]+=.1
    with pytest.raises(ValueError,match='targets differ'):validate(p)
    p=plan();p['command_joints_rad'][7][1]+=.1
    with pytest.raises(ValueError,match='envelope'):requests(p)


def test_native_short_runs_both_targets_with_real_executor_and_fake_io():
    from types import SimpleNamespace
    from piper_l_task.lifecycle import Snapshot
    q=[0.]*6;t=[10.];calls=[]
    def snapshot():return Snapshot((t[0],)*16,tuple(q),tuple(q),(0.,)*6,(True,)*6,ctrl_mode=1,motion_mode=1)
    def call(name,*args):
        calls.append((name,args))
        if name=='move_j':q[:]=args[0]
    def sleep(dt):t[0]+=dt
    def wait(predicate,**kw):
        for _ in range(100):
            sleep(.02);s=snapshot()
            if predicate(s):return s
        raise TimeoutError('fake wait')
    p=SimpleNamespace(speed_percent=5,read=lambda phase:snapshot(),clock=lambda:t[0],sleep=sleep,
        emit=lambda *args:None,call=call,wait=wait,check_speed=lambda s,**kw:True,
        port=SimpleNamespace(tabletop_view_ready=lambda:True,native_motion_done=lambda:True))
    run(p,plan())
    targets=[args[0]for name,args in calls if name=='move_j']
    assert len(targets)==2 and targets[-1]==[0.]*6
    assert all(name not in ('enable','reset','move_gripper_m')for name,args in calls)
