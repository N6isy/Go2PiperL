import math
import pytest
from piper_l_task.calibration_sweep import wrist_path,calibration_start
from piper_l_task.bench_calibration_wrist import BenchCalibrationWrist,CalibrationObservationUnavailable
from piper_l_task.lifecycle import Snapshot


class Bench:
    def __init__(self):
        self.t=10.; self.q=self.m=(math.pi/2,0.,0.,0.,0.,0.)
        self.goals=[]; self.bad_motor=False; self.drift=False
        self.policy=BenchCalibrationWrist(self,self.read,clock=lambda:self.t,
            sleep=self.sleep,emit=lambda *_:None,speed_percent=1)
    def sleep(self,dt): self.t+=dt
    def read(self,_): return Snapshot((self.t,)*16,self.q,self.m,(0.,)*6,(True,)*6,ctrl_mode=1)
    def set_speed_percent(self,x): assert x==1
    def set_motion_mode(self,x): assert x=='j'
    def calibration_view_ready(self): return True
    def move_j(self,q):
        self.goals.append(q); self.q=tuple(q)
        if not self.bad_motor: self.m=self.q
        if self.drift: self.q=(self.q[0],math.radians(.6),*self.q[2:])


def test_wrist_path_changes_only_wrist_one_degree_per_goal():
    start=(math.pi/2,0.,0.,math.radians(-12),0.,0.)
    path=wrist_path(start,10,8)
    for q in path:
        assert max(abs(a-b) for a,b in zip(q,start))<=math.radians(1)+1e-12
        assert q[:3]==(math.pi/2,0.,0.) and q[5]==0.
        start=q
    assert start[3:5]==pytest.approx((math.radians(10),math.radians(8)))


def test_only_wrist_waypoint_moved_and_held():
    b=Bench(); b.policy.move_to(12,0)
    assert len(b.goals)==12
    assert b.q==pytest.approx((math.pi/2,0.,0.,math.radians(12),0.,0.))


@pytest.mark.parametrize('failure',['bad_motor','drift'])
def test_fault_prevents_remaining_waypoints(failure):
    b=Bench(); setattr(b,failure,True)
    with pytest.raises((RuntimeError,TimeoutError)): b.policy.move_to(12,0)
    assert len(b.goals)==1


def test_unplanned_target_never_sends_control():
    b=Bench()
    with pytest.raises(ValueError): b.policy.move_to(100,0)
    assert not b.goals and not b.policy.wrote


def test_zero_start_does_not_silently_swing_base_to_ninety():
    with pytest.raises(ValueError): calibration_start((0.,)*6)


def test_missing_camera_holds_before_first_command():
    b=Bench(); b.calibration_view_ready=lambda:False
    with pytest.raises(CalibrationObservationUnavailable): b.policy.move_to(12,0)
    assert not b.goals and not b.policy.wrote


def test_occlusion_return_only_retraces_tiny_negative_pitch_to_zero():
    b=Bench(); b.q=b.m=(math.pi/2,0.,0.,0.,math.radians(-3),0.)
    b.calibration_view_ready=lambda:False
    b.policy.return_from_occlusion()
    assert len(b.goals)==3
    assert b.q[4]==pytest.approx(0.)
    assert [math.degrees(q[4]) for q in b.goals]==pytest.approx([-2,-1,0])


def test_occlusion_return_cannot_bypass_gate_for_a_general_pose():
    b=Bench(); b.q=b.m=(math.pi/2,0.,0.,0.,math.radians(-8),0.)
    with pytest.raises(ValueError): b.policy.return_from_occlusion()
    assert not b.goals and not b.policy.wrote
