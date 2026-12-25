from dataclasses import replace
import math
import pytest
from piper_l_task.lifecycle import Snapshot
from piper_l_task.bench_home import BenchHome, near_home

Q = tuple(math.radians(x) for x in (0,-2.57,2.57,0,28.44,0))


class Bench:
    def __init__(self, *, stopped=True):
        self.t = 10.
        self.q = self.motors = Q
        self.enabled = not stopped
        self.status = 1 if stopped else 0
        self.ctrl, self.mode = (0,255) if stopped else (1,1)
        self.calls, self.rows = [], []
        self.no_motion = False
        self.protection = False
        self.missing = False
        self.force_drift = False
        self.enable_drift = False
        self.resetting = False
        self.home_at = None
        self.ctrl_only = False
        self.policy = BenchHome(self,self.read,clock=lambda:self.t,sleep=self.sleep,
                               emit=lambda phase,s:self.rows.append((phase,s)))
    def sleep(self, dt):
        self.t += dt
        if self.home_at is not None and self.t-self.home_at > .15 and not self.no_motion:
            self.q = (0.,)*6
            if not self.ctrl_only: self.motors = (0.,)*6
    def read(self, phase):
        if self.missing: raise ValueError('stale source')
        status = 7 if self.protection else self.status
        q = self.q
        if self.enable_drift and phase == 'enable': q = (math.radians(1),)+q[1:]
        if self.force_drift and phase == 'hold': q = (math.radians(.4),)+q[1:]
        return Snapshot((self.t,)*16,q,self.motors,(0.,)*6,(self.enabled,)*6,
                        ctrl_mode=self.ctrl,arm_status=status,motion_mode=self.mode)
    def reset(self):
        self.calls.append('reset')
        self.status,self.enabled,self.ctrl,self.mode = 0,False,0,255
    def set_speed_percent(self,x):
        assert x == 5
        self.calls.append('speed')
        self.mode = 255
    def set_standby(self):
        self.calls.append('standby')
        self.ctrl = 0
    def set_motion_mode(self,x):
        assert x == 'j'
        self.calls.append('mode')
        self.ctrl,self.mode = 1,1
    def enable(self,x):
        assert x == 255
        self.calls.append('enable')
        self.enabled = True
    def move_j(self,q):
        assert q == [0.]*6
        self.calls.append('home')
        self.home_at = self.t


def test_prepare_no_target_no_calibration_then_home_hold():
    b = Bench()
    b.policy.prepare()
    assert b.calls == ['reset','standby','speed','mode','enable']
    b.policy.home_and_hold(hold_seconds=5.)
    assert b.calls == ['reset','standby','speed','mode','enable','speed','mode','home']
    assert b.rows[-1][0] == 'HOME_AND_TELEMETRY_HOLD_VERIFIED'


def test_normal_enabled_start_never_resets_or_enables_again():
    b = Bench(stopped=False)
    b.policy.prepare()
    assert b.calls == ['speed','mode']


@pytest.mark.parametrize('q', [(.1,)+Q[1:], (0.,-.1)+Q[2:], (0.,0.,.1,0.,0.,0.),
                             (0.,0.,0.,0.,1.,0.), (float('nan'),)*6, (0.,)*5])
def test_restricted_start_does_not_open_general_out_of_bounds_recovery(q):
    with pytest.raises(ValueError): near_home(q)


def test_protection_before_write_aborts_without_reset():
    b = Bench()
    b.protection = True
    with pytest.raises(RuntimeError): b.policy.prepare()
    assert b.calls == [] and not b.policy.wrote


def test_enable_pose_change_fails_before_home():
    b = Bench()
    b.enable_drift = True
    with pytest.raises(RuntimeError, match='unexpected pose change'): b.policy.prepare()
    assert 'home' not in b.calls


@pytest.mark.parametrize('failure', ['no_motion','ctrl_only','force_drift'])
def test_false_arrival_or_hold_drift_fails_without_retry(failure):
    b = Bench(stopped=False)
    setattr(b,failure,True)
    with pytest.raises((RuntimeError,TimeoutError)): b.policy.home_and_hold(hold_seconds=5.)
    assert b.calls == ['speed','mode','home']


def test_missing_feedback_during_motion_is_immediate_not_success():
    b = Bench(stopped=False)
    original = b.move_j
    def target(q):
        original(q)
        b.missing = True
    b.move_j = target
    with pytest.raises(ValueError): b.policy.home_and_hold()
    assert b.calls == ['speed','mode','home']


def test_reset_transient_gets_new_stable_baseline():
    b = Bench()
    original = b.read
    def read(phase):
        s = original(phase)
        if phase == 'reset' and b.t < 11.:
            return replace(s,joints=(0.,)*6,motors=(0.,)*6,arm_status=5,joint_fault=True)
        return s
    b.policy.read = read
    b.policy.prepare()
    assert b.calls == ['reset','standby','speed','mode','enable']


def test_mode_never_verified_cannot_enable_or_move():
    b = Bench()
    def stuck(x): b.calls.append('mode')
    b.set_motion_mode = stuck
    with pytest.raises(TimeoutError): b.policy.prepare()
    assert b.calls == ['reset','standby','speed','mode']


def test_reset_transient_normal_status_angles_not_treated_as_final_pose():
    b = Bench()
    original = b.read
    reset_started = [None]
    def read(phase):
        s = original(phase)
        if phase == 'reset':
            if reset_started[0] is None: reset_started[0] = b.t
            if b.t-reset_started[0] < 1.5:
                return replace(s,joints=(0.,0.,0.,math.radians(18),0.,0.))
        return s
    b.policy.read = read
    b.policy.prepare()
    assert b.calls == ['reset','standby','speed','mode','enable']


def test_reset_settled_outside_recovery_envelope_still_cannot_enable():
    b = Bench()
    original = b.read
    def read(phase):
        s = original(phase)
        if phase == 'reset': return replace(s,joints=(0.,0.,0.,math.radians(18),0.,0.))
        return s
    b.policy.read = read
    with pytest.raises(ValueError): b.policy.prepare()
    assert b.calls == ['reset']


def test_ended_teach_near_zero_can_prepare_through_standby():
    b = Bench(stopped=False)
    b.q = b.motors = tuple(math.radians(x) for x in (1.2,4.5,-1.3,.5,-3.1,-2.9))
    b.ctrl = 2
    original = b.read
    def read(phase):
        s = original(phase)
        return replace(s,teach_status=2) if s.ctrl_mode == 2 else s
    b.policy.read = read
    b.policy.prepare()
    assert b.calls == ['reset','standby','speed','mode','enable']


def test_ended_teach_not_near_zero_cannot_reset_or_switch():
    b = Bench(stopped=False)
    b.ctrl = 2
    original = b.read
    b.policy.read = lambda phase: replace(original(phase),teach_status=2)
    with pytest.raises(ValueError,match='near-zero'): b.policy.prepare()
    assert b.calls == []


def test_active_teach_cannot_be_automatically_exited():
    b = Bench(stopped=False)
    b.ctrl = 2
    original = b.read
    b.policy.read = lambda phase: replace(original(phase),teach_status=1)
    with pytest.raises(RuntimeError): b.policy.prepare()
    assert b.calls == []


def test_reset_waits_for_standby_ack_instead_of_rejecting_old_teach_frame():
    b = Bench(stopped=False)
    b.q = b.motors = (0.,)*6
    b.ctrl = 2
    original = b.read
    reset_at = [None]
    reset = b.reset
    def send_reset():
        reset_at[0] = b.t
        reset()
    b.reset = send_reset
    def read(phase):
        s = original(phase)
        if phase == 'preflight': return replace(s,teach_status=2)
        if phase == 'reset' and b.t-reset_at[0] < .1:
            return replace(s,ctrl_mode=2,teach_status=2,enabled=(True,)*6)
        return s
    b.policy.read = read
    b.policy.prepare()
    assert b.calls == ['reset','standby','speed','mode','enable']
