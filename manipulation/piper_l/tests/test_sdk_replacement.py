import math
import pytest
from piper_l_task.sdk_geometry import SdkGeometry,pose6
from piper_l_task.sdk_native_joint import eligible,follow


class MathArm:
    def set_tcp_offset(self,p):self.offset=p
    def fk(self,q):return [0,0,.2,0,0,0]
    def get_flange2tcp_pose(self,p):return p[:2]+[p[2]+self.offset[2]]+p[3:]
    def get_tcp2flange_pose(self,p):return p[:2]+[p[2]-self.offset[2]]+p[3:]


def test_geometry_uses_sdk_public_apis_without_connect_or_control():
    g=SdkGeometry((0,0,.1425,0,0,0),arm=MathArm())
    flange=g.fk([0]*6);tcp=g.flange_to_tcp(flange)
    assert tcp[2]==pytest.approx(.3425)
    assert g.tcp_to_flange(tcp)==pytest.approx(flange)
    with pytest.raises(ValueError):pose6([0,0,0,0,2,0])
    with pytest.raises(ValueError):g.fk([float('nan')]*6)


def test_native_target_must_preserve_whole_checked_path_not_just_endpoints():
    assert eligible([[0,0],[0,.1],[0,.2]])
    assert not eligible([[0,0],[.1,0],[.1,.2]])
    assert not eligible([[0,0],[0,.2],[0,.1]])
    assert not eligible([[0,0],[.1,.2]])
    assert not eligible([[0,0],[0,0]])


def test_native_interface_refuses_multiaxis_before_any_sdk_call():
    class NoCalls:pass
    with pytest.raises(ValueError,match='single-axis'):
        follow(NoCalls(),[[0,0],[.1,.2]],None,None,readiness=None,target_then_mode=False,rate=1)


def test_native_single_joint_sends_one_target_and_waits_for_measured_endpoint():
    from types import SimpleNamespace
    calls=[]
    goal=(.2,0,0,0,0,0);state=SimpleNamespace(joints=goal)
    p=SimpleNamespace(port=SimpleNamespace(tabletop_view_ready=lambda:True),
        clock=lambda:10.,call=lambda *args:calls.append(args),emit=lambda *a:None,
        reference=SimpleNamespace(endpoint_errors=lambda s,g:[abs(a-b)for a,b in zip(s.joints,g)]))
    p.wait=lambda predicate,**kw:state if predicate(state) else pytest.fail('unverified endpoint')
    result=follow(p,[(0,)*6,(.1,0,0,0,0,0),goal],state,lambda s:(s.joints,True),
        readiness=None,target_then_mode=True,rate=1)
    assert result is state
    assert calls==[('move_j',list(goal)),('set_motion_mode','j')]
