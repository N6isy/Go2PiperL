import copy
import math
from types import SimpleNamespace
import numpy as np
import pytest
from piper_l_task.sdk_native_motion import compile_request,execute
from piper_l_task.near_zero_feedback import NearZeroReference
from piper_l_task.lifecycle import Snapshot


class Model:
    def fk(self,q):
        t=np.eye(4);t[:3,3]=q[:3];return t


class Sdk:
    def tcp_to_flange(self,p):return p[:2]+[p[2]-.1425]+p[3:]
    def fk(self,q):return list(q[:2])+[q[2]-.1425,0.,0.,0.]


def request(phase='lift'):
    start=[.1,.1,-.1,0,.3,0];goal=[.12,.1,-.1,0,.3,0]
    return compile_request(start,[goal],phase,model=Model(),sdk_geometry=Sdk())


def test_cartesian_native_target_uses_sdk_tcp_conversion():
    r=request();assert r['api']=='move_l' and r['target'][2]==pytest.approx(-.2425)
    assert r['hardware_execution_permitted'] is False
    assert request('carry')['api']=='move_j'


def test_source_corner_is_not_silently_collapsed_into_endpoint():
    r=request();start=r['start_joints_rad'];middle=start.copy();middle[1]+=.03
    result=compile_request(start,[middle,r['goal_joints_rad']],'carry',model=Model(),sdk_geometry=Sdk())
    assert result['backend']=='checked_stream'
    result=compile_request(start,[middle,start],'carry',model=Model(),sdk_geometry=Sdk())
    assert result['backend']=='checked_stream'


def policy(r):
    start=tuple(r['start_joints_rad']);goal=tuple(r['goal_joints_rad']);clock=[10.];calls=[];done=[]
    snapshot=lambda q,mode:Snapshot((clock[0],)*16,q,q,(0.,)*6,(True,)*6,ctrl_mode=1,motion_mode=mode)
    initial=snapshot(start,1)
    def sdk_done():done.append(1);return len(done)>=2
    mode=[1]
    def call(*args):
        calls.append(args)
        if args[0]=='set_motion_mode':mode[0]=1 if args[1]=='j'else 2
    p=SimpleNamespace(speed_percent=5,reference=NearZeroReference(initial),
        clock=lambda:clock[0],read=lambda phase:initial,
        call=call,emit=lambda *args:None,
        check_speed=lambda s,**kw:True,port=SimpleNamespace(tabletop_view_ready=lambda:True,native_motion_done=sdk_done))
    def wait(predicate,**kwargs):
        for _ in range(10):
            clock[0]+=.02
            s=snapshot(goal,mode[0])
            if predicate(s):return s
        raise TimeoutError('test endpoint unverified')
    p.wait=wait
    return p,initial,calls,done


@pytest.mark.parametrize('phase',['lift','carry'])
def test_native_one_target_requires_sdk_done_and_measured_endpoint(phase):
    r=request(phase);p,s,calls,done=policy(r)
    result=execute(p,r,s,authorize=lambda _:True)
    assert result.joints==tuple(r['goal_joints_rad']) and len(done)>=2
    expected=['set_speed_percent','set_motion_mode',r['api']]
    if phase=='lift':expected+=['move_j','set_motion_mode']
    assert [name for name,*_ in calls]==expected
    assert result.motion_mode==1


def test_missing_native_authorization_cannot_set_speed_mode_or_target():
    r=request();p,s,calls,_=policy(r)
    with pytest.raises(ValueError,match='qualification missing'):execute(p,r,s,authorize=None)
    assert not calls


def test_modified_native_target_or_source_is_rejected_before_writes():
    for field in ('target','source_path'):
        r=request();p,s,calls,_=policy(r)
        if field=='target':r[field][0]+=.1
        else:r[field][0][0]+=.1
        with pytest.raises(ValueError,match='changed'):execute(p,r,s,authorize=lambda _:True)
        assert not calls


def test_live_start_is_checked_again_after_authorization():
    r=request();p,s,calls,_=policy(r)
    def authorize(_):
        from dataclasses import replace
        p.read=lambda phase:replace(s,enabled=(False,)*6)
        return True
    with pytest.raises(RuntimeError,match='handoff changed'):execute(p,r,s,authorize=authorize)
    assert not calls


def test_existing_executor_routes_native_request_without_entering_stream():
    from piper_l_task.trajectory_stream import follow
    r=request();p,s,calls,_=policy(r)
    p.native_request_selector=lambda points,phase:r
    p.native_path_authorizer=lambda _:True
    result=follow(p,r['start_joints_rad'],[r['goal_joints_rad']],s)
    assert result.joints==tuple(r['goal_joints_rad'])
    assert sum(c[0]=='move_l'for c in calls)==1
    assert sum(c[0]=='move_j'for c in calls)==1  # stationary L->J handoff only


def test_sdk_completion_without_actual_position_cannot_release_handoff():
    r=request();p,s,calls,_=policy(r)
    from dataclasses import replace
    def stuck(predicate,**kwargs):
        predicate(replace(s,motion_mode=2))
        raise TimeoutError('no measured endpoint')
    p.wait=stuck;p.port.native_motion_done=lambda:True
    with pytest.raises(TimeoutError):execute(p,r,s,authorize=lambda _:True)
    assert not any(c[0]=='move_j'for c in calls)  # no J handoff before measured arrival


def test_mode_handoff_drift_is_not_accepted_as_native_success():
    r=request();p,s,calls,_=policy(r);original=p.wait;count=[0]
    def drift(predicate,**kwargs):
        count[0]+=1
        if count[0]==1:return original(predicate,**kwargs)
        from dataclasses import replace
        q=list(r['goal_joints_rad']);q[0]+=math.radians(.2)
        return predicate(replace(s,joints=tuple(q),motion_mode=1))
    p.wait=drift
    with pytest.raises(RuntimeError,match='handoff moved'):execute(p,r,s,authorize=lambda _:True)
