import math
from dataclasses import replace
import pytest
from piper_l_task.velocity_monitor import VelocityMonitor
from piper_l_task.lifecycle import Snapshot


def sample(t,velocity=0.,position=0.):
    return Snapshot((t,)*16,(0.,)*6,(0.,)*4+(math.radians(position),0.),
        (0.,)*4+(math.radians(velocity),0.),(True,)*6,ctrl_mode=1,motion_mode=1)


def test_isolated_report_pauses_then_resolves_without_rewriting_it():
    m=VelocityMonitor();m.observe(sample(10.),10.,reference_rate_deg_s=5.)
    raw=sample(10.01,31.627,.17)
    assert m.observe(raw,10.01,reference_rate_deg_s=5.)['verdict']=='pending'
    assert math.degrees(raw.velocities[4])==pytest.approx(31.627)
    result=m.observe(sample(10.02,0.,.17),10.02,reference_rate_deg_s=5.)
    assert result['verdict']=='ok'
    assert result['events'][0]['event']=='ISOLATED_SPEED_SAMPLE_RESOLVED'


def test_persistent_high_with_measured_position_motion_stops_at30ms():
    m=VelocityMonitor()
    for i in range(3):
        assert m.observe(sample(10.+i*.01,18,i*.1),10.+i*.01,reference_rate_deg_s=5.)['verdict']=='pending'
    result=m.observe(sample(10.03,18,.3),10.03,reference_rate_deg_s=5.)
    assert result['verdict']=='stop' and 'position change' in result['reason']


def test_stable_positions_allow_bounded_disagreement_then_require_raw_recovery():
    m=VelocityMonitor()
    for i in range(9):
        r=m.observe(sample(10.+i*.01,-17.4),10.+i*.01,reference_rate_deg_s=5.)
        assert r['verdict']=='pending'
    assert m.observe(sample(10.09,0),10.09,reference_rate_deg_s=5.)['verdict']=='ok'


def test_quiet_position_is_not_unlimited_permission_to_ignore_speed():
    m=VelocityMonitor()
    for i in range(20):assert m.observe(sample(10.+i*.01,18),10.+i*.01,reference_rate_deg_s=5.)['verdict']=='pending'
    r=m.observe(sample(10.2,18),10.2,reference_rate_deg_s=5.)
    assert r['verdict']=='stop' and r['reason']=='velocity/position disagreement timeout'


def test_stale_controller_cannot_support_extended_motor_speed_disagreement():
    s=sample(10.05,18);s=replace(s,source_times=s.source_times[:3]+(10.,)+s.source_times[4:])
    r=VelocityMonitor().observe(s,10.05,reference_rate_deg_s=5.)
    assert r['verdict']=='stop' and 'controller position' in r['reason']


def test_recorded_40ms_velocity_position_disagreement_waits_without_claiming_success():
    import json
    from pathlib import Path
    data=json.loads((Path(__file__).parent/'fixtures/velocity_position_disagreement_20261111.json').read_text())
    m=VelocityMonitor();events=[]
    for row in data['samples']:
        r=m.observe(Snapshot(**row['snapshot']),row['now'],reference_rate_deg_s=5.)
        assert r['verdict']!='stop';events.extend(r['events'])
    assert r['verdict']=='pending'
    assert any(e['event']=='SPEED_POSITION_DISAGREEMENT_PENDING' for e in events)


def test_repeated_poll_of_one_frame_does_not_count_but_cannot_hide_stale_pending():
    m=VelocityMonitor();s=sample(10.,31.)
    for i in range(20):assert m.observe(s,10.+i*.001,reference_rate_deg_s=5.)['verdict']=='pending'
    assert m.observe(s,10.031,reference_rate_deg_s=5.)['verdict']=='stop'


def test_slow_snapshot_poll_is_not_a_gap_when_receive_thread_proves_continuity():
    m=VelocityMonitor()
    s=replace(sample(10.,18),motor_interval_max_s=(.01,)*6)
    assert m.observe(s,10.,reference_rate_deg_s=5.)['verdict']=='pending'
    later=replace(sample(10.04,18),motor_interval_max_s=(.0101,)*6)
    result=m.observe(later,10.04,reference_rate_deg_s=5.)
    assert result['verdict']=='pending'
    assert any(e['event']=='MONITOR_POLL_DELAY_CAN_CONTINUOUS' for e in result['events'])


@pytest.mark.parametrize('evidence',[(),(.04,)*6,(0.,)*6])
def test_real_or_unproven_gap_still_stops_pending_motion(evidence):
    m=VelocityMonitor();m.observe(sample(10.,18),10.,reference_rate_deg_s=5.)
    result=m.observe(replace(sample(10.04,18),motor_interval_max_s=evidence),10.04,reference_rate_deg_s=5.)
    assert result['verdict']=='stop' and 'gap' in result['reason']


def test_recorded_snapshot_gap_does_not_override_continuous_raw_can_evidence():
    import json
    from pathlib import Path
    fixture=json.loads((Path(__file__).parent/'fixtures/receiver_continuous_poll_gap_20261111.json').read_text())
    m=VelocityMonitor();events=[]
    for r in fixture['samples']:
        result=m.observe(Snapshot(**r['snapshot']),r['now'],reference_rate_deg_s=5.)
        assert result['verdict']!='stop';events.extend(result['events'])
    assert result['verdict']=='pending'
    assert any(e['event']=='MONITOR_POLL_DELAY_CAN_CONTINUOUS' for e in events)


@pytest.mark.parametrize('rate,speed',[(0,51),(2,53),(5,56)])
def test_instantaneous_boundary_depends_on_reference_and_existing_corridor(rate,speed):
    result=VelocityMonitor().observe(sample(10.,speed),10.,reference_rate_deg_s=rate)
    assert result['verdict']=='stop' and 'instantaneous' in result['reason']


def test_position_motion_stops_even_with_zero_velocity_reports():
    m=VelocityMonitor();result=None
    for i in range(6):result=m.observe(sample(10.+i*.01,0.,i*.2),10.+i*.01,reference_rate_deg_s=5.)
    assert result['verdict']=='stop' and 'encoder motion' in result['reason']


@pytest.mark.parametrize('bad',['nan','time','missing'])
def test_bad_feedback_is_not_tolerated_as_a_spike(bad):
    m=VelocityMonitor();s=sample(10.)
    if bad=='nan':s=replace(s,velocities=(float('nan'),)+(0.,)*5)
    if bad=='time':s=replace(s,source_times=(9.,)*16)
    if bad=='missing':s=replace(s,motors=(0.,)*5)
    with pytest.raises(ValueError):m.observe(s,10.,reference_rate_deg_s=5.)


def test_stream_waits_for_new_sample_without_sending_target_during_pending():
    from test_tabletop_hover import fixture
    r,p,plan=fixture();p.speed_percent=5
    r.set_speed_percent=lambda value:None
    plan.update(execution_mode='timed_stream',speed_percent=5)
    original=p.read;pending_at=None;sent_at_pending=None;resolved=False
    def read(phase):
        nonlocal pending_at,sent_at_pending,resolved
        s=original(phase)
        if phase=='trajectory_stream' and len(r.targets)>2:
            if pending_at is None:pending_at=r.t;sent_at_pending=len(r.targets)
            if r.t-pending_at<.02:
                assert len(r.targets)==sent_at_pending
                return replace(s,velocities=(0.,)*4+(math.radians(31.),0.))
            resolved=True
        return s
    p.read=read;p.hover(plan)
    assert resolved and r.targets[-1]==pytest.approx(plan['goal_joints_rad'])


def test_normal_hold_tolerates_single_frame_but_still_rejects_pose_drift():
    from piper_l_task.hold_evidence import HoldEvidence
    s=sample(10.);h=HoldEvidence(s,adaptive_velocity=True)
    h.check(sample(10.01,31.),10.01);h.check(sample(10.02),10.02)
    with pytest.raises(RuntimeError,match='position drift'):h.check(sample(10.03,0.,.3),10.03)
