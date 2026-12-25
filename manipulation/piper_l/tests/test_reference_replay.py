import copy
import struct

import pytest

from piper_l_task.reference_replay import analyze_first_target


def trace():
    def frame(i,t,data,rx=True):
        return dict(kind='can_rx',id=f'{i:03X}',kernel_wall=t,data=data.hex(),received=rx)
    rows=[]
    for t in (9.995,10.005,10.015,10.025):
        for i in range(6):
            rows.append(frame(0x251+i,t-.001,struct.pack('>hhi',0,0,0)))
        for i in range(3):
            rows.append(frame(0x2A5+i,t,struct.pack('>ii',0,-1680 if i==0 and t>10 else 0)))
    for i in range(3):
        rows.append(frame(0x155+i,10.+i*.0001,struct.pack('>ii',0,0),False))
    rows.append(frame(0x150,10.03,bytes.fromhex('0100000000000000'),False))
    return rows


def test_raw_jump_with_stationary_motor_and_transmit_echo():
    result=analyze_first_target(trace())
    assert result['axes'][1]['controller_delta_deg']==pytest.approx(-1.68)
    assert result['axes'][1]['motor_delta_deg']==0
    assert result['damped_stop_after_command_ms']==pytest.approx(30)
    assert result['root_cause_confirmed'] is False
    assert result['target_from_local_can_echo_deg']==[0]*6


@pytest.mark.parametrize('case',['missing_command','missing_motor','old_motor','not_echo'])
def test_incomplete_or_stale_evidence_cannot_be_presented_as_diagnosis(case):
    rows=copy.deepcopy(trace())
    if case=='missing_command':rows=[r for r in rows if r['id']!='157']
    if case=='missing_motor':rows=[r for r in rows if r['id']!='252']
    if case=='old_motor':
        for r in rows:
            if r['id']=='252':r['kernel_wall']-=.1
    if case=='not_echo':
        for r in rows:
            if r['id']=='155':r['received']=True
    with pytest.raises(ValueError):analyze_first_target(rows)
