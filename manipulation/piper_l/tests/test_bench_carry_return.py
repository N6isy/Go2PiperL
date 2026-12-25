import math
import pytest
from piper_l_task.bench_carry_return import BenchCarryReturn,PayloadRetentionLost,retention_check_required
from piper_l_task.lifecycle import Snapshot
from piper_l_task.feedback import Sample


def rig(monkeypatch,*,lose_at_carry=False):
    class Rig:
        t=10.;q=(1.6,1.5,-.75,0.,.85,.09);width=.0548;force=-1.;actions=[];moves=[]
        def read(self,_):return Snapshot((self.t,)*16,self.q,self.q,(0.,)*6,(True,)*6,ctrl_mode=1,motion_mode=1)
        def sleep(self,dt):self.t+=dt
        def set_speed_percent(self,v):assert v==1
        def set_motion_mode(self,v):assert v=='j'
        def grip(self):return Sample(self.t,('width',self.width,self.force,64),'')
    r=Rig();r.actions=[];r.moves=[]
    start=list(r.q);lift=list(start);lift[1]+=.1;carry=list(start);carry[1]-=.1
    def phase(name,a,b):return dict(phase=name,type='ARM_JOINT_PROPOSAL',from_joints_rad=a,
        goal_joints_rad=b,command_joints_rad=[b])
    p=dict(start_joints_rad=start,initial_gripper_width_m=r.width,stages=[
        phase('lift',start,lift),phase('carry',lift,carry),phase('return_to_lift',carry,lift),
        phase('replace',lift,start),dict(phase='open_release',type='GRIPPER_PROPOSAL',target_width_m=.0955),
        phase('retreat',start,lift)])
    def follow(policy,a,points,snapshot,**kw):
        assert kw['target_then_mode'] is True
        r.moves.append(policy.phase);r.q=tuple(points[-1]);r.t+=.1
        if lose_at_carry and policy.phase=='carry':r.force=0.
        return r.read('end')
    monkeypatch.setattr('piper_l_task.bench_carry_return.follow',follow)
    class Jaws:
        def __init__(self,*a,**kw):assert kw['force_n']==1
        def open(self,width):
            assert r.q==tuple(start)
            assert r.moves==['lift','carry','return_to_lift','replace']
            r.actions.append('open_at_original_support');r.width=width
    monkeypatch.setattr('piper_l_task.bench_carry_return.CubeGripper',Jaws)
    c=BenchCarryReturn(r,r.read,clock=lambda:r.t,sleep=r.sleep,emit=lambda *_:None,speed_percent=1)
    return r,p,c


def test_loaded_carry_precedes_return_and_release_without_regrip_or_reset(monkeypatch):
    r,p,c=rig(monkeypatch);c.run_cycle(p,r.grip)
    assert r.moves==['lift','carry','return_to_lift','replace','retreat']
    assert r.actions==['open_at_original_support']
    assert not c.payload_retention_active


def test_fixed_carry_dwell_monitors_retention_for_requested_duration(monkeypatch):
    r,p,c=rig(monkeypatch);p['stages'][1]['hold_seconds']=3.
    times=[];original=r.grip
    def gripper():
        if c.phase=='carry_hold':times.append(r.t)
        return original()
    c.run_cycle(p,gripper)
    assert len(times)>100 and times[-1]-times[0]>=2.95


def test_invalid_dwell_rejected_before_movement(monkeypatch):
    r,p,c=rig(monkeypatch);p['stages'][1]['hold_seconds']=float('inf')
    with pytest.raises(ValueError,match='bounded carry dwell'):c.run_cycle(p,r.grip)
    assert not r.moves


def test_loss_of_retention_aborts_without_lowering_or_opening(monkeypatch):
    r,p,c=rig(monkeypatch,lose_at_carry=True)
    with pytest.raises(PayloadRetentionLost):c.run_cycle(p,r.grip)
    assert r.moves==['lift','carry'] and r.actions==[]


@pytest.mark.parametrize('age,width,force,flags,reason',[
    (.01,.0047,-1.04,64,'从 6.3 mm 变为 4.7 mm'),
    (.01,.0063,0.,64,'夹持力 0.000 N 超出'),
    (.01,.0063,-1.04,0,'夹爪反馈无效'),
    (.31,.0063,-1.04,64,'夹爪反馈时间异常'),
])
def test_retention_stop_identifies_measured_trigger(monkeypatch,age,width,force,flags,reason):
    r,_,c=rig(monkeypatch)
    c.payload_retention_active=True;c.held_width=.0063
    sample=Sample(r.t-age,('width',width,force,flags),'')
    with pytest.raises(PayloadRetentionLost,match=reason):
        c.check_payload(sample)


def test_retention_does_not_exceed_limit_due_to_float_roundoff(monkeypatch):
    r,_,c=rig(monkeypatch)
    c.payload_retention_active=True
    c.held_width=6300*1e-6
    c.check_payload(Sample(r.t,('width',4800*1e-6,-1.04,64),''))


def test_wrong_phase_order_is_rejected_before_any_actuation(monkeypatch):
    r,p,c=rig(monkeypatch);p['stages'][1],p['stages'][4]=p['stages'][4],p['stages'][1]
    with pytest.raises(ValueError,match='phase order'):c.run_cycle(p,r.grip)
    assert r.moves==[] and r.actions==[]


def test_payload_fault_does_not_block_arm_feedback_needed_to_stop_and_hold():
    for phase in ('tracking_stop_feedback','tracking_stop_verify','speed_stop_preflight',
                  'speed_stop_verify','timeout_hold_precheck','timeout_position_hold'):
        assert not retention_check_required(phase)
    for phase in ('trajectory_stream','carry_hold','release_completed','tracking_stop_ignore_me'):
        assert retention_check_required(phase)


def test_automatic_follow_must_pass_after_lift_before_any_carry_target(monkeypatch):
    r,p,c=rig(monkeypatch);c.automatic_follow_required=True;c.payload_vision={'configured':True};checks=[]
    def prepare(s, read):
        assert not r.moves
        checks.append('prepare')
    c.prepare_visual_follow=prepare
    def verify(s,read):
        assert r.moves==['lift'];checks.append('follow');return s
    c.verify_visual_follow=verify;c.run_cycle(p,r.grip)
    assert checks==['prepare','follow'] and r.moves[1]=='carry'


def test_failed_visual_follow_keeps_payload_and_never_carries_or_releases(monkeypatch):
    r,p,c=rig(monkeypatch);c.automatic_follow_required=True;c.payload_vision={'configured':True}
    c.prepare_visual_follow=lambda *_:None
    def reject(*a):raise PayloadRetentionLost('object left on table')
    c.verify_visual_follow=reject
    with pytest.raises(PayloadRetentionLost):c.run_cycle(p,r.grip)
    assert r.moves==['lift'] and not r.actions


@pytest.mark.parametrize('lose_clamp',[False,True])
def test_bowl_checks_clamp_after_lift_then_carries_without_rgb(monkeypatch,lose_clamp):
    r,p,c=rig(monkeypatch)
    r.width=.004
    p.update(target_class='bowl',task_mode='carry-held',stages=p['stages'][:2],
             initial_gripper_width_m=r.width)
    c.bowl_mechanical_retention=True
    c.use_sdk_checked_waypoints=True
    events={}
    c.emit=lambda name,data:events.update({name:data})
    c.prepare_visual_follow=lambda *_:pytest.fail('bowl must not preload RGB')
    c.verify_visual_follow=lambda *_:pytest.fail('bowl must not run RGB follow')
    def grip():
        if lose_clamp and r.moves==['lift']:
            r.force=0.
        return r.grip()
    if lose_clamp:
        with pytest.raises(PayloadRetentionLost):c.run_cycle(p,grip)
        assert r.moves==['lift'] and 'BOWL_LIFT_RETENTION_CHECKED' not in events
    else:
        c.run_cycle(p,grip)
        assert r.moves==['lift','carry']
        assert events['PICK_LIFT_CARRY_HELD']['bowl_lift_retention_checked'] is True
        assert events['PICK_LIFT_CARRY_HELD']['physical_object_follow_verified'] is False
    assert not r.actions


@pytest.mark.parametrize('loaded_width,force,should_carry',[
    (.0043,-1.04,True),(.0004,-1.04,False),(.026,-1.04,False),(.0043,0.,False),
])
def test_bowl_uses_absolute_clamp_evidence_instead_of_initial_width_delta(monkeypatch,loaded_width,force,should_carry):
    r,p,c=rig(monkeypatch)
    r.width=.0063
    p.update(target_class='bowl',task_mode='carry-held',stages=p['stages'][:2],
             initial_gripper_width_m=r.width)
    c.bowl_mechanical_retention=True
    c.use_sdk_checked_waypoints=True
    def grip():
        if r.moves==['lift']:
            r.width,r.force=loaded_width,force
        return r.grip()
    if should_carry:
        c.run_cycle(p,grip)
        assert r.moves==['lift','carry']
    else:
        with pytest.raises(PayloadRetentionLost):c.run_cycle(p,grip)
        assert r.moves==['lift']
    assert not r.actions


@pytest.mark.parametrize('ready', [False, True])
def test_vision_timeout_stops_at_correct_stage_and_terminates_only_child(monkeypatch, tmp_path, ready):
    import io
    from pathlib import Path
    r,p,c=rig(monkeypatch)
    c.automatic_follow_required=True
    c.payload_vision=dict(output=tmp_path/'follow.json', reference=tmp_path/'reference.json', python='python3')
    requests=[]

    class RequestPipe(io.BytesIO):
        def write(self, data):
            assert r.moves == ['lift']
            assert (tmp_path/'follow.pose.json').is_file()
            requests.append(data)
            return super().write(data)

    class VisionChild:
        stdin=RequestPipe()
        returncode=None
        def poll(self):return self.returncode
        def terminate(self):self.returncode=-15

    child=VisionChild()
    def spawn(args, **kwargs):
        assert r.moves == []
        assert not (tmp_path/'follow.pose.json').exists()
        if ready:
            Path(args[args.index('--preload-ready')+1]).touch()
        return child

    monkeypatch.setattr('piper_l_task.bench_carry_return.subprocess.Popen',spawn)
    message='visual verification timeout' if ready else 'model preload timeout'
    with pytest.raises(PayloadRetentionLost,match=message):
        c.run_cycle(p,r.grip)
    assert r.moves==(['lift'] if ready else [])
    assert requests==([b'verify\n'] if ready else [])
    assert not r.actions
    assert child.returncode==-15


def test_missing_automatic_verifier_is_rejected_before_lift(monkeypatch):
    r,p,c=rig(monkeypatch);c.automatic_follow_required=True
    with pytest.raises(ValueError,match='verifier'):c.run_cycle(p,r.grip)
    assert not r.moves and not r.actions
