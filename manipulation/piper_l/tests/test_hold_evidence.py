from dataclasses import replace
import math
import pytest
from piper_l_task.lifecycle import Snapshot
from piper_l_task.hold_evidence import HoldEvidence
import json
from pathlib import Path


def zero():
    return Snapshot((10.,)*16,(0.,)*6,(0.,.012,-.008,0.,-.008,0.),
                    (0.,)*6,(True,)*6,ctrl_mode=1,motion_mode=1)


def test_recorded_single_j6_velocity_report_does_not_trigger_hold_failure():
    s = zero()
    h = HoldEvidence(s)
    for t in (10.,10.1,10.2): h.check(s,t)
    # Exact triggering frame from first incremental zero record: positions did
    # not move; velocity alone was 0.011 rad/s for J6 (about 0.63 deg/s).
    h.check(replace(s,velocities=(0.,)*5+(.011,)),10.3)
    for t in (10.32,10.5,11.): h.check(s,t)


def test_persistent_velocity_is_not_ignored_even_if_positions_are_constant():
    s = zero()
    h = HoldEvidence(s)
    moving = replace(s,velocities=(0.,)*5+(.011,))
    h.check(moving,10.)
    with pytest.raises(RuntimeError,match='persistent'): h.check(moving,10.21)


def test_sign_reversing_reports_with_both_positions_in_same_bin_do_not_fake_directional_motion():
    s=zero();h=HoldEvidence(s)
    for i in range(60):
        speed=math.radians(4.4 if i%8<4 else -3.8)
        h.check(replace(s,velocities=(0.,speed,0.,0.,0.,0.)),10.+i*.02)


def test_sign_changes_cannot_hide_measured_motion_above_stationary_bin():
    s=zero();h=HoldEvidence(s)
    for i in range(10):
        moving=replace(s,joints=(math.radians(.06),)+(0.,)*5,
                       velocities=(.02*(-1 if i%2 else 1),)+(0.,)*5)
        h.check(moving,10.+i*.02)
    with pytest.raises(RuntimeError,match='persistent'):h.check(moving,10.22)


def test_recorded_gripper_preparation_window_with_reversing_velocity_and_static_encoders():
    data=json.loads((Path(__file__).parent/'fixtures/gripper_prepare_stationary_20261106.json').read_text())
    hold=None;readings=[]
    for row in data['samples']:
        s=Snapshot(**row['snapshot'])
        if hold is None:hold=HoldEvidence(s,goal=s.joints)
        hold.check(s,row['now']);readings.append(s.velocities[1])
    assert min(readings)<0<max(readings)
    assert data['samples'][-1]['now']-data['samples'][0]['now']>.2


@pytest.mark.parametrize('which', ['controller','motor','speed','disable','mode','driver'])
def test_material_faults_still_immediate(which):
    s = zero()
    h = HoldEvidence(s)
    if which == 'controller': s = replace(s,joints=(math.radians(.3),)+(0.,)*5)
    if which == 'motor': s = replace(s,motors=(math.radians(.3),)+s.motors[1:])
    if which == 'speed': s = replace(s,velocities=(math.radians(26),)+(0.,)*5)
    if which == 'disable': s = replace(s,enabled=(False,)+(True,)*5)
    if which == 'mode': s = replace(s,ctrl_mode=2)
    if which == 'driver': s = replace(s,driver_fault=True)
    with pytest.raises(RuntimeError): h.check(s,10.)
