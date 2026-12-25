import json
import math
import time
from dataclasses import replace

import pytest

from piper_l_task.bench_restart import BenchRestart
from piper_l_task.motion_latch import require_motion_latch_clear
from test_incremental_zero import Rig


def folded():
    r=Rig();r.q=r.m=tuple(map(math.radians,(91,-2,2,3,2,-1)))
    r.policy=BenchRestart(r,r.read,clock=lambda:r.t,sleep=r.sleep,
                         emit=lambda phase,state:r.events.append(phase),speed_percent=1)
    return r


def test_manual_comparison_sends_one_whole_target_then_mode_and_holds():
    r=folded();calls=[];move=r.move_j
    r.set_speed_percent=lambda x:calls.append(('speed',x))
    r.set_motion_mode=lambda x:calls.append(('mode',x))
    def target(q):calls.append(('target',q));move(q)
    r.move_j=target
    r.policy.recover_segments(observation=True,manual_first_target_only=True)
    assert [v[0] for v in calls]==['speed','mode','target','mode']
    assert len(r.targets)==1
    assert tuple(map(math.degrees,r.targets[0]))==pytest.approx((91,0,0,3,2,-1))
    assert r.events[-1]=='MANUAL_FIRST_TARGET_AND_HOLD_VERIFIED_NOT_FULL_RECOVERY'
    assert 'OBSERVATION_FOLD_AND_TELEMETRY_HOLD_VERIFIED' not in r.events


@pytest.mark.parametrize('observation,pose',[(False,(91,-2,2,3,2,-1)),
                                          (True,(91,0,0,3,27,-1))])
def test_large_or_zero_recovery_cannot_be_disguised_as_small_comparison(observation,pose):
    r=folded();r.q=r.m=tuple(map(math.radians,pose))
    with pytest.raises(ValueError):r.policy.recover_segments(observation=observation,manual_first_target_only=True)
    assert not r.policy.wrote and not r.targets


def test_only_small_checked_prefix_can_run_when_wrist_recovery_would_be_large():
    r=folded();q=list(r.q);q[4]=math.radians(27);r.q=r.m=tuple(q)
    r.policy.recover_segments(observation=True,manual_first_target_only=True)
    assert len(r.targets)==1
    assert r.targets[0][4]==math.radians(27)


def test_reference_jump_still_fails_without_accepting_new_offset():
    r=folded();q=list(r.q);q[1]=math.radians(-.905);r.q=r.m=tuple(q);read=r.read
    def jumped(phase):
        s=read(phase)
        if r.pending:
            q=list(s.joints);q[1]-=math.radians(1.679)
            return replace(s,joints=tuple(q))
        return s
    r.policy.read=jumped
    with pytest.raises(RuntimeError,match='controller envelope'):
        r.policy.recover_segments(observation=True,manual_first_target_only=True)
    assert len(r.targets)==1
    assert 'MANUAL_FIRST_TARGET_AND_HOLD_VERIFIED_NOT_FULL_RECOVERY' not in r.events


def test_diagnostic_recovery_permission_never_allows_full_motion(tmp_path):
    p=tmp_path/'latch.json';p.write_text(json.dumps(dict(all_bench_motion_suspended=True,
        supported_contact_recovery=dict(contact_cleared_and_supported=True,
            confirmed_wall_s=time.time(),manual_first_target_only=True))))
    require_motion_latch_clear(p,stage='restart-prepare')
    require_motion_latch_clear(p,stage='restart-observe',manual_first_target=True)
    for stage in ('restart-observe','restart-zero','protected-first-grasp','tabletop-hover'):
        with pytest.raises(ValueError):require_motion_latch_clear(p,stage=stage)
    with pytest.raises(ValueError):
        require_motion_latch_clear(p,stage='protected-first-grasp',manual_first_target=True)
