import json
import math
import subprocess
import sys
import time
from pathlib import Path

import pytest

from piper_l_task.bench_failure import ReportedSpeedLimitExceeded
from piper_l_task.bench_restart import BenchRestart
from piper_l_task.motion_latch import require_motion_latch_clear
from test_incremental_zero import Rig


def rig():
    r=Rig();r.q=r.m=tuple(map(math.radians,(91.342,0,0,2.986,27.116,-1.217)))
    r.policy=BenchRestart(r,r.read,clock=lambda:r.t,sleep=r.sleep,
                         emit=lambda phase,state:r.events.append(phase),speed_percent=1)
    return r


def test_recovery_interpolates_whole_polyline_with_target_then_mode_and_one_final_hold():
    r=rig();calls=[];times=[];move=r.move_j
    def target(q):calls.append('target');times.append(r.t);move(q)
    r.move_j=target;r.set_motion_mode=lambda mode:calls.append('mode')
    r.policy.recover_stream()
    assert len(r.targets)>600
    assert calls[0]=='mode'
    assert calls[1:3]==['target','mode']
    assert calls[3:]==['target']*(len(r.targets)-1)
    assert r.targets[-1]==pytest.approx((math.pi/2,0,0,0,0,0))
    assert all(max(abs(a-b) for a,b in zip(x,y))<=math.radians(.051)
               for x,y in zip(r.targets,r.targets[1:]))
    assert all(b-a<.25 for a,b in zip(times,times[1:]))
    assert r.events[-1]=='CONTINUOUS_OBSERVATION_RECOVERY_AND_HOLD_VERIFIED'
    assert 'RECOVERY_SEGMENT_VERIFIED' not in r.events


@pytest.mark.parametrize('pose',[(91,-.1,0,0,27,0),(0,0,0,0,27,0),(91,0,0,0,37,0)])
def test_unreviewed_or_illegal_start_never_sends_a_target(pose):
    r=rig();r.q=r.m=tuple(map(math.radians,pose))
    with pytest.raises(ValueError):r.policy.recover_stream()
    assert not r.targets and not r.policy.wrote


def test_speed_guard_remains_active_and_no_second_target_follows_fault():
    r=rig();r.overspeed=True
    with pytest.raises(ReportedSpeedLimitExceeded):r.policy.recover_stream()
    assert len(r.targets)==1
    assert 'CONTINUOUS_OBSERVATION_RECOVERY_AND_HOLD_VERIFIED' not in r.events


def test_scoped_permission_does_not_unlock_prepare_other_recovery_or_grasp(tmp_path):
    path=tmp_path/'latch.json';path.write_text(json.dumps(dict(all_bench_motion_suspended=True,
        supported_contact_recovery=dict(contact_cleared_and_supported=True,
            confirmed_wall_s=time.time(),continuous_recovery_only=True))))
    require_motion_latch_clear(path,stage='restart-observe',recovery_stream=True)
    for stage in ('restart-prepare','restart-observe','restart-zero','tabletop-hover','protected-first-grasp'):
        with pytest.raises(ValueError):require_motion_latch_clear(path,stage=stage)
    with pytest.raises(ValueError):require_motion_latch_clear(path,stage='protected-first-grasp',recovery_stream=True)


def test_recovery_flag_requires_exact_stage_and_stream_geometry_before_can(tmp_path):
    out=tmp_path/'must_not_exist.jsonl'
    script=Path(__file__).resolve().parents[1]/'tools/run_bench_home.py'
    result=subprocess.run([sys.executable,str(script),'--channel','can0','--stage','restart-observe',
        '--commission-recovery-stream','--output',str(out)],capture_output=True,text=True,timeout=3)
    assert result.returncode==2 and 'recovery stream requires' in result.stderr
    assert not out.exists()
