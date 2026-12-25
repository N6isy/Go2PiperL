from types import SimpleNamespace
import pytest
from piper_l_task.cube_gripper import CubeGripper


class Rig:
    def __init__(self):
        self.t=1.;self.width=.0946;self.flags=0;self.force=0.;self.targets=[];self.object_width=.05;self.contact_force=.5
        self.control=CubeGripper(self,self.read,lambda:None,clock=lambda:self.t,sleep=self.sleep)
    def sleep(self,dt):self.t+=dt
    def read(self):return SimpleNamespace(timestamp=self.t,values=('width',self.width,self.force,self.flags))
    def move_gripper_m(self,*,value,force):
        self.targets.append((value,force));self.flags=64
        self.width=max(value,self.object_width)
        self.force=self.contact_force if value<self.object_width else 0.


def test_enable_retains_measured_width_and_close_needs_stable_contact():
    r=Rig();r.control.enable_hold()
    assert r.targets==[(.0946,1.)]
    r.sleep(.02);r.control.open(.06)
    r.sleep(.02);proof=r.control.close(.05)
    assert proof['contact_candidate'] and not proof['object_lift_verified']
    assert proof['width_m']==pytest.approx(.05)


def test_no_force_evidence_never_claims_grasp_and_never_releases():
    r=Rig();r.flags=64;r.contact_force=0
    with pytest.raises(TimeoutError):r.control.close(.05)
    assert len(r.targets)==1
    with pytest.raises(RuntimeError,match='latched'):r.control.open(.06)
    assert len(r.targets)==1


def test_stable_width_and_force_do_not_confirm_contact_before_arm_settles():
    r=Rig();r.flags=64
    r.control.contact_ready=lambda:r.t>=1.9
    proof=r.control.close(.05)
    assert r.t>=1.9 and proof['contact_candidate']
    assert r.targets==[(.048,1.)]


def test_stale_feedback_blocks_writes():
    r=Rig();r.control.read=lambda:SimpleNamespace(timestamp=0.,values=('width',.0946,0.,64))
    with pytest.raises(RuntimeError,match='stale'):r.control.open(.06)
    assert not r.targets


def test_excess_force_blocks_next_action():
    r=Rig();r.flags=64;r.force=3
    with pytest.raises(RuntimeError,match='force'):r.control.close(.05)
    assert not r.targets


def test_empty_preparation_accepts_plausible_open_feedback_but_never_overrange_command():
    r=Rig();r.width=.1026
    proof=r.control.prepare_open_empty(.095)
    assert r.targets==[(.095,1.)]
    assert proof['width_m']==.095 and proof['flags']==64
    assert not proof['contact_candidate'] and not proof['object_lift_verified']


def test_already_enabled_matching_empty_opening_is_verified_without_jaw_write():
    r=Rig();r.width=.095;r.flags=64
    proof=r.control.prepare_open_empty(.0955)
    assert r.targets==[]
    assert r.t>=1.5 and proof['width_m']==.095


def test_disabled_matching_empty_jaws_still_require_enable_command():
    r=Rig();r.width=.095;r.flags=0
    r.control.prepare_open_empty(.0955)
    assert r.targets==[(.0955,1.)]


@pytest.mark.parametrize('initial',[0.,.048])
def test_recovery_opening_can_start_closed_only_with_checked_width_range(initial):
    r=Rig();r.width=initial
    proof=r.control.prepare_open_empty(.0955,checked_opening_range=(0.,.0965))
    assert r.targets==[(.0955,1.)]
    assert proof['width_m']==.0955
    assert proof['flags']==64


def test_recovery_opening_blocks_changed_start_width():
    r=Rig();r.width=.046
    with pytest.raises(ValueError,match='bounded jaws'):
        r.control.prepare_open_empty(.0955,checked_opening_range=(.047,.0965))
    assert r.targets==[]


def test_recovery_opening_detects_width_escaping_reviewed_range():
    r=Rig();r.width=.048

    def send(**kw):
        r.targets.append(kw['value'])
        r.width=.098

    r.control.effector=SimpleNamespace(move_gripper_m=send)
    with pytest.raises(RuntimeError,match='left the collision-checked width range'):
        r.control.prepare_open_empty(.0955,checked_opening_range=(.047,.0965))
    assert r.targets==[.0955]


def test_already_open_jaws_still_check_arm_hold_and_do_not_write_on_failure():
    r=Rig();r.width=.095;r.flags=64
    def guard():
        if r.t>1.2:raise RuntimeError('arm hold drift')
    r.control.guard=guard
    with pytest.raises(RuntimeError,match='arm hold drift'):r.control.prepare_open_empty(.0955)
    assert r.targets==[]


@pytest.mark.parametrize('width,target',[(.05,.095),(.106,.095),(.1026,.07)])
def test_empty_preparation_does_not_accept_unknown_start_or_closing_target(width,target):
    r=Rig();r.width=width
    with pytest.raises((ValueError,RuntimeError)):r.control.prepare_open_empty(target)
    assert not r.targets


def test_pending_arm_velocity_resolves_before_any_new_jaw_write():
    r=Rig();r.flags=64;sent=[];original=r.move_gripper_m
    def send(**kw):
        sent.append(r.t);original(**kw)
    r.control.effector.move_gripper_m=send
    r.control.guard=lambda:r.t>=1.08
    r.control.open(.06)
    assert sent and sent[0]>=1.08


def test_unresolved_arm_velocity_never_sends_a_jaw_command():
    r=Rig();r.control.guard=lambda:False
    with pytest.raises(RuntimeError,match='velocity pending'):r.control.enable_hold()
    assert not r.targets


def test_known_cube_contact_at54point9mm_keeps48mm_target_and_requires_force():
    r=Rig();r.flags=64;r.object_width=.0549;r.contact_force=-1.04
    result=r.control.close(.05)
    assert r.targets==[(.048,1.)]
    assert result['contact_candidate'] and result['width_m']==pytest.approx(.0549)
    assert not result['object_lift_verified']


@pytest.mark.parametrize('obstruction',[0.,.08])
def test_empty_closure_or_obstruction_beyond_cube_diagonal_cannot_pass(obstruction):
    r=Rig();r.flags=64;r.object_width=obstruction;r.contact_force=.5
    with pytest.raises(TimeoutError):r.control.close(.05)


def test_rotated_cube_diagonal_contact_is_a_candidate_not_verified_lift():
    r=Rig();r.flags=64;r.object_width=.05*2**.5
    result=r.control.close(.05)
    assert result['contact_candidate'] and not result['object_lift_verified']


@pytest.mark.parametrize('estimated_width',[.031,.04,.05])
def test_zucchini_fixed_d1_closure_accepts_measured_contact_not_estimated_width(estimated_width):
    r=Rig();r.flags=64;r.object_width=.031
    result=r.control.close(estimated_width,target_class='zucchini')
    assert r.targets==[(.006,1.)]
    assert result['contact_candidate'] and result['width_m']==pytest.approx(.031)
    assert not result['object_lift_verified']


@pytest.mark.parametrize('contact_width,force',[(0.,.5),(.0064,.352),(.060,.5),(.031,0.)])
def test_zucchini_fixed_command_cannot_certify_empty_or_no_force(contact_width,force):
    r=Rig();r.flags=64;r.object_width=contact_width;r.contact_force=force
    with pytest.raises(TimeoutError):r.control.close(.04,target_class='zucchini')


def test_same_zucchini_contact_at21point1mm_with_measured_force_is_accepted():
    r=Rig();r.flags=64;r.object_width=.0203;r.contact_force=-.352
    result=r.control.close(.04,target_class='zucchini')
    assert r.targets==[(.006,1.)]
    assert result['contact_candidate'] and result['width_m']==pytest.approx(.0203)
    assert result['object_lift_verified'] is False


@pytest.mark.parametrize('rim_estimate',[.004,.009,.014])
def test_bowl_keeps_d1_zero_close_target_and_accepts_real_rim_contact(rim_estimate):
    r=Rig();r.flags=64;r.object_width=.004;r.contact_force=-.3
    result=r.control.close(rim_estimate,target_class='bowl')
    assert r.targets==[(0.,1.)]
    assert result['contact_candidate'] and result['width_m']==pytest.approx(.004)
    assert not result['object_lift_verified']


@pytest.mark.parametrize('width,force',[(0.,.3),(.001,.3),(.03,.3),(.004,0.)])
def test_bowl_fixed_close_rejects_empty_no_force_and_large_obstruction(width,force):
    r=Rig();r.flags=64;r.object_width=width;r.contact_force=force
    with pytest.raises(TimeoutError):r.control.close(.009,target_class='bowl')


def test_transient_repeated_timestamp_waits_for_next_fresh_frame():
    r=Rig();r.flags=64
    calls=0
    def read_with_jitter():
        nonlocal calls
        calls+=1
        # Simulate one poll arriving before the next 20ms CAN gripper frame.
        ts=r.t-.02 if calls==3 else r.t
        return SimpleNamespace(timestamp=ts,values=('width',r.width,r.force,r.flags))
    r.control.read=read_with_jitter
    proof=r.control.close(.05)
    assert proof['contact_candidate'] and proof['width_m']==pytest.approx(.05)


def test_stuck_repeated_timestamp_still_raises_stale():
    r=Rig();r.flags=64
    r.control.sample()
    stuck_ts=r.t
    r.control.read=lambda:SimpleNamespace(timestamp=stuck_ts,values=('width',r.width,r.force,r.flags))
    with pytest.raises(RuntimeError,match='stale'):
        r.control.sample()
