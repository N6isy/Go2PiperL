import math
import pytest
from piper_l_task.bench_teach_recovery import BenchTeachRecovery
from piper_l_task.lifecycle import Snapshot


class Bench:
    def __init__(self):
        self.t=10.; self.q=self.m=tuple(math.radians(v) for v in (89.946,.367,-.046,0,2.404,0))
        self.ctrl,self.mode,self.teach=2,1,2
        self.enabled=True; self.calls=[]; self.bad_motor=False
        self.policy=BenchTeachRecovery(self,self.read,clock=lambda:self.t,
            sleep=self.sleep,emit=lambda *_:None,speed_percent=1)
    def sleep(self,dt): self.t+=dt
    def read(self,_):return Snapshot((self.t,)*16,self.q,self.m,(0.,)*6,(self.enabled,)*6,
        ctrl_mode=self.ctrl,motion_mode=self.mode,teach_status=self.teach)
    def set_standby(self): self.calls.append('standby');self.ctrl=0
    def set_speed_percent(self,x):assert x==1;self.calls.append('speed');self.ctrl,self.mode=1,255
    def set_motion_mode(self,x):assert x=='j';self.calls.append('mode');self.ctrl,self.mode=1,1
    def move_j(self,q):
        self.calls.append(tuple(q));self.q=tuple(q)
        if not self.bad_motor:self.m=self.q


def test_modern_ended_teach_keeps_base_and_never_resets_or_disables():
    b=Bench(); b.policy.recover_observe()
    assert b.calls[:3]==['standby','speed','mode']
    goals=[x for x in b.calls if isinstance(x,tuple)]
    assert [math.degrees(q[4]) for q in goals]==pytest.approx([2,1,0])
    assert all(q[0]==pytest.approx(math.pi/2) for q in goals)
    assert b.enabled and (b.ctrl,b.mode)==(1,1)


@pytest.mark.parametrize('teach',[1,3])
def test_recording_or_replay_refuses_before_writes(teach):
    b=Bench();b.teach=teach
    with pytest.raises((RuntimeError,ValueError)):b.policy.recover_observe()
    assert not b.calls and not b.policy.wrote


def test_disabled_arm_is_not_automatically_enabled():
    b=Bench();b.enabled=False
    with pytest.raises(RuntimeError):b.policy.recover_observe()
    assert not b.calls


def test_feedback_mismatch_prevents_next_target():
    b=Bench();b.bad_motor=True
    # First small correction can remain inside the endpoint tolerance;
    # subsequent full-degree movement must not pass with frozen motors.
    with pytest.raises((RuntimeError,TimeoutError)):b.policy.recover_observe()
    assert len([x for x in b.calls if isinstance(x,tuple)])<3


def test_unrelated_large_pose_is_not_a_general_teach_exit():
    b=Bench();b.q=(0.,)*6
    with pytest.raises(ValueError):b.policy.recover_observe()
    assert not b.calls


def test_standby_waits_for_actual_mode_ack_instead_of_old_teach_frame():
    b=Bench();old_sleep=b.sleep
    def standby():b.calls.append('standby');b.ack_at=b.t+.1
    def sleep(dt):
        old_sleep(dt)
        if b.ctrl==2 and hasattr(b,'ack_at') and b.t>=b.ack_at:b.ctrl=0
    b.set_standby=standby;b.policy.sleep=sleep
    b.policy.recover_observe()
    assert b.calls[:3]==['standby','speed','mode']
