from dataclasses import replace
import math
from piper_l_task.velocity_monitor import VelocityMonitor
from piper_l_task.lifecycle import Snapshot


def snapshot(t,position,raw=20):
    q=(0.,)*4+(math.radians(position),0.)
    return Snapshot((t,)*16,q,q,(0.,)*4+(math.radians(raw),0.),(True,)*6,ctrl_mode=1,motion_mode=1)


def test_normal_reference_motion_is_not_stationary_overspeed_corroboration():
    m=VelocityMonitor()
    for i in range(5):
        s=snapshot(10+i*.01,i*.0764)
        r=m.observe(s,10+i*.01,reference_rate_deg_s=8)
        assert r['verdict']=='pending'  # no further command while speed uncertain
    assert m.observe(snapshot(10.05,.31,0),10.05,reference_rate_deg_s=8)['verdict']=='ok'


def test_position_corroborated_excess_motion_still_stops():
    m=VelocityMonitor()
    for i in range(4):r=m.observe(snapshot(10+i*.01,i*.16),10+i*.01,reference_rate_deg_s=8)
    assert r['verdict']=='stop'
    assert r['reference_motion_budget_deg']<r['position_range_deg']


def test_normal_motion_cannot_ignore_reported_speed_indefinitely():
    m=VelocityMonitor()
    for i in range(20):
        r=m.observe(snapshot(10+i*.01,i*.07),10+i*.01,reference_rate_deg_s=8)
        assert r['verdict']=='pending'
    r=m.observe(snapshot(10.2,1.4),10.2,reference_rate_deg_s=8)
    assert r['verdict']=='stop' and r['reason']=='velocity/position disagreement timeout'


def test_stationary_hold_keeps_existing_position_change_guard():
    m=VelocityMonitor()
    for i in range(4):r=m.observe(snapshot(10+i*.01,i*.0764),10+i*.01,reference_rate_deg_s=0)
    assert r['verdict']=='stop'


def test_real_nov13_transit_event_remains_pending_without_allowing_next_target():
    import json
    from pathlib import Path
    data=json.loads((Path(__file__).parent/'fixtures/normal_transit_speed_event_20261113.json').read_text())
    m=VelocityMonitor()
    for row in data['samples']:
        result=m.observe(Snapshot(**row['snapshot']),row['now'],reference_rate_deg_s=data['recorded_reference_deg_s'])
        assert result['verdict']!='stop'
    assert result['verdict']=='pending'
