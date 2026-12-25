"""Offline fault injection: no SDK, ROS or CAN imports."""
from dataclasses import replace
import pytest
from piper_l_task.lifecycle import Lifecycle, Snapshot, State

Q = (0., .1, -.1, 0., .3, 0.)

def frame(t, **changes):
    return replace(Snapshot((t,)*16, Q, Q, (0.,)*6, (False,)*6), **changes)

def ready(enabled=False):
    life = Lifecycle()
    for t in (1., 1.2, 1.4, 1.6):
        life.observe(frame(t, enabled=(enabled,)*6), t)
    assert life.state == (State.READY_ENABLED if enabled else State.READY_DISABLED)
    assert life.drain() == ()
    return life

def armed():
    life = ready(True)
    life.prepare_motion(1.6, authorized=True)
    assert [x.api for x in life.drain()] == ['set_speed_percent', 'set_motion_mode']
    for t in (1.7, 1.9, 2.1, 2.3):
        life.observe(frame(t, enabled=(True,)*6, ctrl_mode=1), t)
    assert life.state == State.ARMED
    return life

def test_startup_readonly_not_holding_force_acceptance():
    life = ready()
    assert life.report() == dict(state='ready_disabled',reason='',
        hardware_execution_permitted=False,holding_force_verified=False,transport_attached=False)

@pytest.mark.parametrize('operation', ['enable','reset','prepare','probe','pause','stop'])
def test_write_authorization_required(operation):
    life = ready(True)
    with pytest.raises(PermissionError):
        if operation == 'enable': life.request_enable(1.6)
        if operation == 'reset': life.request_reset(1.6)
        if operation == 'prepare': life.prepare_motion(1.6)
        if operation == 'probe': life.request_probe(Q, 1.6)
        if operation == 'pause': life.request_pause(1.6)
        if operation == 'stop': life.emergency_stop()
    assert life.drain() == ()

def test_recovery_requires_support():
    life = ready()
    for action in (life.request_enable, life.request_reset):
        with pytest.raises(PermissionError): action(1.6, authorized=True)
    assert life.drain() == ()

def test_enable_once_no_motion_or_automatic_retry():
    life = ready()
    life.request_enable(1.6, authorized=True, supported=True)
    assert [x.api for x in life.drain()] == ['enable']
    with pytest.raises(ValueError): life.request_enable(1.6, authorized=True, supported=True)
    for t in (1.7,1.9,2.1,2.3): life.observe(frame(t,enabled=(True,)*6),t)
    assert life.state == State.READY_ENABLED and life.drain() == ()
    assert not life.report()['holding_force_verified']

def test_reset_transient_does_not_use_pre_reset_motion_anchor():
    life = ready()
    life.request_reset(1.6, authorized=True, supported=True)
    assert [x.api for x in life.drain()] == ['reset']
    life.observe(frame(1.7,joints=(0.,)*6,motors=(0.,)*6,arm_status=5,joint_fault=True),1.7)
    assert life.state == State.RESETTING
    new_q = (0.,.2,-.2,0.,.5,0.)
    for t in (1.9,2.1,2.3,2.5): life.observe(frame(t,joints=new_q,motors=new_q),t)
    assert life.state == State.READY_DISABLED and life.target is None
    assert life.drain() == ()

def test_reset_requires_all_sources_after_command_and_times_out():
    life = ready()
    life.request_reset(1.6,authorized=True,supported=True); life.drain()
    life.observe(frame(1.7,source_times=(1.6,)+(1.7,)*15),1.7)
    assert life.state == State.RESETTING and life._stable is None
    life.tick(11.6)
    assert life.state == State.FAULT
    assert [x.api for x in life.drain()] == ['electronic_emergency_stop']
    life.tick(12.); assert life.drain() == ()

@pytest.mark.parametrize('status',[2,3,7,9,10])
def test_reset_other_faults_not_ignored(status):
    life = ready(); life.request_reset(1.6,authorized=True,supported=True); life.drain()
    life.observe(frame(1.7,arm_status=status),1.7)
    assert life.state == State.FAULT
    assert [x.api for x in life.drain()] == ['electronic_emergency_stop']

def test_zero_end_violation_blocked_not_clamped_or_calibrated():
    life = Lifecycle()
    life.observe(frame(1.,joints=(0.,-.04,.04,0.,.5,0.)),1.)
    assert life.state == State.BLOCKED
    with pytest.raises(ValueError): life.request_enable(1.,authorized=True,supported=True)
    assert life.drain() == ()

def test_public_speed_then_j_mode_ff_is_bounded_no_target():
    life = ready(True); life.prepare_motion(1.6,authorized=True)
    assert [(x.api,x.value) for x in life.drain()] == [('set_speed_percent',1),('set_motion_mode','j')]
    life.observe(frame(1.7,ctrl_mode=1,motion_mode=255,enabled=(True,)*6),1.7)
    assert life.state == State.CONFIGURING and life.drain() == ()
    with pytest.raises(ValueError): life.request_probe((.01,)+Q[1:],1.7,authorized=True)
    for t in (1.8,2.,2.2,2.4): life.observe(frame(t,ctrl_mode=1,enabled=(True,)*6),t)
    assert life.state == State.ARMED and life.drain() == ()

def test_unknown_mode_timeout():
    life = ready(True); life.prepare_motion(1.6,authorized=True); life.drain()
    life.observe(frame(1.7,ctrl_mode=1,motion_mode=255,enabled=(True,)*6),1.7)
    life.tick(4.6)
    assert life.state == State.FAULT
    assert [x.api for x in life.drain()] == ['electronic_emergency_stop']

@pytest.mark.parametrize('speed',[0,6,100,True,float('nan')])
def test_speed_limits(speed):
    life = ready(True)
    with pytest.raises(ValueError): life.prepare_motion(1.6,authorized=True,speed_percent=speed)
    assert life.drain() == ()

@pytest.mark.parametrize('kind',['multi','far','nan','bounds','empty'])
def test_invalid_probe_target(kind):
    life = armed(); q=list(Q)
    if kind == 'multi': q[0]+=.01; q[1]+=.01
    if kind == 'far': q[0]+=.1
    if kind == 'nan': q[0]=float('nan')
    if kind == 'bounds': q[1]=-.01
    if kind == 'empty': q=[]
    with pytest.raises(ValueError): life.request_probe(q,2.3,authorized=True)
    assert life.drain() == ()

def test_target_feedback_alone_not_endpoint_and_no_auto_return():
    life=armed(); q=(.01,)+Q[1:]
    life.request_probe(q,2.3,authorized=True)
    assert [x.api for x in life.drain()] == ['move_j']
    for t in (2.4,2.6,2.8,3.): life.observe(frame(t,joints=q,motors=Q,enabled=(True,)*6,ctrl_mode=1),t)
    assert life.state == State.MOVING
    for t in (3.1,3.3,3.5,3.7): life.observe(frame(t,joints=q,motors=q,enabled=(True,)*6,ctrl_mode=1),t)
    assert life.state == State.ARMED and life.drain() == ()

def test_pause_not_reset_or_damped_stop():
    life=armed(); life.request_pause(2.3,authorized=True)
    assert [(x.api,x.value) for x in life.drain()] == [('move_j',Q)]
    for t in (2.4,2.6,2.8,3.): life.observe(frame(t,enabled=(True,)*6,ctrl_mode=1),t)
    assert life.state == State.ARMED and life.drain() == ()

def test_stale_pause_rejected():
    life=armed()
    with pytest.raises(ValueError,match='stale'): life.request_pause(3.,authorized=True)
    assert life.drain() == ()

def test_estop_latched_and_normal_data_never_resumes():
    life=armed(); life.emergency_stop(authorized=True)
    assert [x.api for x in life.drain()] == ['electronic_emergency_stop']
    life.emergency_stop(authorized=True)
    for t in (2.4,2.6,2.8,3.): life.observe(frame(t,enabled=(True,)*6,ctrl_mode=1),t)
    assert life.state == State.FAULT and life.drain() == ()
    with pytest.raises(ValueError): life.request_probe((.01,)+Q[1:],3.,authorized=True)

def test_motion_feedback_loss_no_reenable_after_recovery():
    life=armed(); life.request_probe((.01,)+Q[1:],2.3,authorized=True); life.drain()
    life.observe(frame(2.4,source_times=(1.,)*16),2.4)
    assert life.state == State.FAULT
    assert [x.api for x in life.drain()] == ['electronic_emergency_stop']
    life.observe(frame(2.5,enabled=(True,)*6,ctrl_mode=1),2.5)
    assert life.state == State.FAULT and life.drain() == ()

@pytest.mark.parametrize('index',range(16))
def test_each_source_must_be_fresh(index):
    life=Lifecycle(); stamps=[1.]*16; stamps[index]=.1
    life.observe(frame(1.,source_times=tuple(stamps)),1.)
    assert life.state == State.FAULT and life.drain() == ()

def test_duplicate_source_does_not_add_dwell():
    life=Lifecycle(); life.observe(frame(1.),1.)
    life.observe(frame(1.2,source_times=(1.,)*16),1.2)
    assert life.state == State.OBSERVING
    life.observe(frame(1.4,source_times=(1.,)*16),1.4)
    assert life.state == State.FAULT and life.drain() == ()

@pytest.mark.parametrize('state',[State.ENABLING,State.CONFIGURING,State.MOVING,State.PAUSING])
def test_no_feedback_phase_timeout(state):
    life=ready(True); life.state=state; life._writes_authorized=True; life._deadline=2.
    life.tick(2.)
    assert life.state == State.FAULT
    assert [x.api for x in life.drain()] == ['electronic_emergency_stop']

def test_invalid_clock_rejected():
    life=ready()
    for t in (1.,float('nan'),float('inf')):
        with pytest.raises(ValueError): life.tick(t)
    assert life.drain() == ()

def test_fault_cancels_queued_configuration_before_transport_can_drain_it():
    life=ready(True); life.prepare_motion(1.6,authorized=True)
    life.observe(frame(1.7,driver_fault=True),1.7)
    assert [x.api for x in life.drain()] == ['electronic_emergency_stop']

def test_fault_cancels_queued_target_not_just_active_target():
    life=armed(); life.request_probe((.01,)+Q[1:],2.3,authorized=True)
    life.emergency_stop(authorized=True)
    assert life.target is None
    assert [x.api for x in life.drain()] == ['electronic_emergency_stop']

def test_fault_in_new_status_does_not_wait_for_driver_frames():
    life=armed()
    life.observe(frame(2.4,source_times=(2.4,)+(2.3,)*15,
                       arm_status=7,enabled=(True,)*6,ctrl_mode=1),2.4)
    assert life.state == State.FAULT
    assert [x.api for x in life.drain()] == ['electronic_emergency_stop']

@pytest.mark.parametrize('phase',[State.ENABLING,State.CONFIGURING,State.ARMED])
def test_uncommanded_motion_is_not_rebased_during_control_phases(phase):
    life=armed(); life.state=phase
    life.observe(frame(2.4,joints=(.02,)+Q[1:],enabled=(True,)*6,ctrl_mode=1),2.4)
    assert life.state == State.FAULT
    assert [x.api for x in life.drain()] == ['electronic_emergency_stop']

def test_non_target_axis_keeps_stricter_envelope():
    life=armed(); life.request_probe((.01,)+Q[1:],2.3,authorized=True); life.drain()
    q=list(Q); q[1]+=.015
    life.observe(frame(2.4,joints=tuple(q),enabled=(True,)*6,ctrl_mode=1),2.4)
    assert life.state == State.FAULT

def test_ready_dwell_cannot_bridge_an_unobserved_gap():
    life=Lifecycle(); life.observe(frame(1.),1.)
    life.observe(frame(2.),2.)
    assert life.state == State.OBSERVING

def test_new_fault_not_masked_by_pre_command_low_rate_frames():
    life=armed(); life.request_probe((.01,)+Q[1:],2.3,authorized=True); life.drain()
    life.observe(frame(2.4,source_times=(2.4,)+(2.3,)*15,
                       arm_status=7,enabled=(True,)*6,ctrl_mode=1),2.4)
    assert life.state == State.FAULT
    assert [x.api for x in life.drain()] == ['electronic_emergency_stop']

def test_reset_collision_not_hidden_by_missing_driver_frames():
    life=ready(); life.request_reset(1.6,authorized=True,supported=True); life.drain()
    life.observe(frame(1.7,source_times=(1.,)*16,arm_status=7),1.7)
    assert life.state == State.FAULT
    assert [x.api for x in life.drain()] == ['electronic_emergency_stop']

@pytest.mark.parametrize('script,confirmation',[
    ('run_first_joint_test.py','SUPERVISED_PIPER_L_ONE_DEGREE'),
    ('run_can_j1_probe.py','SUPERVISED_CAN_J1_ONE_DEGREE')])
def test_legacy_execute_is_blocked_before_importing_sdk(script,confirmation):
    import subprocess
    import sys
    from pathlib import Path
    tool=Path(__file__).parents[1]/'tools'/script
    result=subprocess.run([sys.executable,str(tool),'--channel','can0','--execute',
                           '--confirm',confirmation],capture_output=True,text=True,timeout=5.)
    assert result.returncode == 2
    assert 'Live execution suspended' in result.stderr
    assert 'FIRMWARE' not in result.stdout
