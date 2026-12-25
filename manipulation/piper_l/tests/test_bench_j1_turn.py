import math
import pytest
from piper_l_task.bench_j1_turn import BenchJ1Turn
from piper_l_task.lifecycle import Snapshot


class Bench:
    def __init__(self):
        self.t = 10.
        self.q = self.m = (0.,)*6
        self.goals = []
        self.bad_motor = self.drift = self.stalled = False
        self.policy = BenchJ1Turn(self,self.read,clock=lambda:self.t,
            sleep=self.sleep,emit=lambda *_:None,speed_percent=1)
    def sleep(self,dt): self.t += dt
    def read(self,_):
        return Snapshot((self.t,)*16,self.q,self.m,(0.,)*6,(True,)*6,
            ctrl_mode=1,arm_status=0,motion_mode=1)
    def set_speed_percent(self,s): assert s==1
    def set_motion_mode(self,s): assert s=='j'
    def move_j(self,q):
        self.goals.append(q)
        if not self.stalled: self.q = tuple(q)
        if not self.bad_motor: self.m = self.q
        if self.drift: self.q = (self.q[0],math.radians(.6),0.,0.,0.,0.)


def test_left_quarter_turn_has_ninety_small_legal_goals():
    b = Bench(); b.policy.turn_left()
    assert len(b.goals)==90
    assert b.goals[-1]==[math.pi/2,0.,0.,0.,0.,0.]
    prior = 0.
    for q in b.goals:
        assert 0<q[0]-prior<=math.radians(1)+1e-12
        assert q[1:]==[0.]*5
        prior = q[0]


def test_nonzero_start_never_sends_any_control():
    b = Bench(); b.q = (math.radians(1),0.,0.,0.,0.,0.)
    with pytest.raises(ValueError,match='verified six-axis zero'): b.policy.turn_left()
    assert not b.goals and not b.policy.wrote


@pytest.mark.parametrize('failure',['bad_motor','drift','stalled'])
def test_false_arrival_or_off_axis_motion_prevents_next_goal(failure):
    b = Bench(); setattr(b,failure,True)
    with pytest.raises((RuntimeError,TimeoutError)): b.policy.turn_left()
    assert len(b.goals)==1
