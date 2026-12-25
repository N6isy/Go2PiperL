import math
from dataclasses import replace
import pytest
from piper_l_task.bench_home import BenchHome
from piper_l_task.lifecycle import Snapshot, bounded


class Rig:
    def __init__(self):
        self.t = 10.
        self.q = tuple(math.radians(x) for x in (0,-2.5,1.7,.3,22.4,-.9))
        self.m = self.q
        self.targets,self.events = [],[]
        self.pending = None
        self.no_motion = False
        self.overspeed = False
        self.policy = BenchHome(self,self.read,clock=lambda:self.t,sleep=self.sleep,
                               emit=lambda p,x:self.events.append(p),speed_percent=1)
    def set_speed_percent(self,x): assert x == 1
    def set_motion_mode(self,x): assert x == 'j'
    def move_j(self,q):
        bounded(q)
        self.targets.append(tuple(q))
        self.pending = (self.t,tuple(q))
    def sleep(self,dt):
        self.t += dt
        if self.pending and self.t-self.pending[0]>.1 and not self.no_motion:
            self.q = self.m = self.pending[1]
    def read(self,phase):
        v = math.radians(30) if self.overspeed and self.pending else 0.
        return Snapshot((self.t,)*16,self.q,self.m,(v,)*6,(True,)*6,ctrl_mode=1,motion_mode=1)


def test_legalize_then_one_degree_checkpoint_is_not_home_success():
    r = Rig()
    r.policy.incremental_zero(max_steps=1)
    assert len(r.targets)==2
    assert r.targets[0][1:3] == (0.,0.)
    assert math.degrees(r.targets[0][4]) == pytest.approx(22.4)
    assert math.degrees(r.targets[1][4]) == pytest.approx(21.4)
    assert 'CHECKPOINT_NOT_YET_AT_ZERO' in r.events
    assert 'HOME_AND_TELEMETRY_HOLD_VERIFIED' not in r.events


def test_all_incremental_goals_are_legal_and_at_most_one_degree_after_boundary():
    r = Rig()
    r.policy.incremental_zero(max_steps=40,hold_seconds=5.)
    assert r.events[-1] == 'HOME_AND_TELEMETRY_HOLD_VERIFIED'
    for a,b in zip(r.targets,r.targets[1:]):
        assert max(abs(x-y) for x,y in zip(a,b))<=math.radians(1)+1e-12
    assert max(abs(v) for v in r.q)<=math.radians(.15)


@pytest.mark.parametrize('fault', ['no_motion','overspeed'])
def test_incremental_fault_does_not_send_next_step(fault):
    r = Rig()
    setattr(r,fault,True)
    with pytest.raises((RuntimeError,TimeoutError)): r.policy.incremental_zero(max_steps=40)
    assert len(r.targets)==1


def test_incremental_refuses_higher_speed():
    r = Rig()
    r.policy.speed_percent = 5
    with pytest.raises(ValueError): r.policy.incremental_zero()
    assert r.targets == []


def test_small_velocity_reports_cannot_block_positionally_stable_endpoint():
    r = Rig()
    read = r.read
    def telemetry(phase):
        s = read(phase)
        # Repeated tiny velocity reports reset the old .5 s velocity dwell,
        # despite controller and motor positions staying at the commanded goal.
        if phase.startswith('incremental_step'):
            return replace(s,velocities=(0.,)*5+(.011,))
        return s
    r.policy.read = telemetry
    r.policy.incremental_zero(max_steps=1)
    assert 'INCREMENTAL_STEP_VERIFIED' in r.events
    assert 'CHECKPOINT_NOT_YET_AT_ZERO' in r.events


def test_near_zero_intermediate_target_is_avoided_and_commands_end_exact_zero():
    r = Rig()
    r.q = r.m = tuple(math.radians(x) for x in (0,0,0,-.642,.722,-1.283))
    r.policy.incremental_zero(max_steps=40,hold_seconds=5.)
    assert math.degrees(r.targets[0][5]) == pytest.approx(-1.)
    previous = tuple(math.radians(x) for x in (0,0,0,-.642,.722,-1.283))
    for q in r.targets:
        assert max(abs(a-b) for a,b in zip(q,previous))<=math.radians(1)+1e-12
        previous = q
    assert r.targets[-1] == (0.,)*6
    assert r.events[-1] == 'HOME_AND_TELEMETRY_HOLD_VERIFIED'
