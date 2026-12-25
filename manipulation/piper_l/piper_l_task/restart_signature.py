"""Recognize the observed first-target discrepancy, not its unproven cause."""
import math


def first_target_resync_candidate(rows):
    failures=[r for r in rows if r.get('phase')=='FAILED_NO_AUTOMATIC_RETRY']
    if len(failures)!=1 or failures[0].get('data')!="RuntimeError('incremental controller envelope exceeded')":
        return False
    commands=[r['data'] for r in rows if r.get('phase')=='command']
    if len([c for c in commands if c.get('api')=='move_j'])!=1:return False
    states=[r['data'] for r in rows if r.get('phase')=='boundary_correction']
    if len(states)<2:return False
    origin=states[0]
    def degdelta(a,b):return [math.degrees(x-y) for x,y in zip(a,b)]
    try:
        expected=(0.,-.72,.475,0.,.49,0.)
        for s in states:
            if any(len(s[k])!=6 or not all(math.isfinite(v) for v in s[k]) for k in ('joints','motors','velocities')):
                return False
            if (len(s['enabled'])!=6 or not all(v is True for v in s['enabled']) or s['driver_fault'] or s['joint_fault']
                or (s['ctrl_mode'],s['arm_status'],s['motion_mode'],s['teach_status'])!=(1,0,1,0)):
                return False
            if max(abs(v) for v in degdelta(s['motors'],origin['motors']))>.25:return False
            if max(abs(math.degrees(v)) for v in s['velocities'])>25:return False
        # Both the initial unchanged snapshot and at least one actual jump.
        jump=degdelta(states[1]['joints'],origin['joints'])
        if max(abs(a-b) for a,b in zip(jump,expected))>.1:return False
        for s in states[1:]:
            if max(abs(v) for v in degdelta(s['joints'],states[1]['joints']))>.1:return False
        return True
    except (KeyError,TypeError,ValueError):return False


def require_resync_start(state,rows,now):
    """Immediate, one-shot desktop sync only; never a general fault reset."""
    from .bench_restart import restart_start
    if not first_target_resync_candidate(rows):
        raise ValueError('不匹配首次目标反馈跳变，不自动同步')
    stopped=next(r for r in rows if r.get('phase')=='FAILED_NO_AUTOMATIC_RETRY')
    at=stopped.get('monotonic')
    if not isinstance(at,(int,float)) or not math.isfinite(at) or not 0<=now-at<=30:
        raise ValueError('首次跳变证据不是本次即时恢复记录，不自动同步')
    reference=[r['data']for r in rows if r.get('phase')=='boundary_correction'][-1]
    for k in ('joints','motors','velocities'):
        if len(state.get(k,()))!=6 or not all(math.isfinite(v)for v in state[k]):
            raise ValueError('同步前反馈不完整')
    enabled=list(state.get('enabled',()))
    if (enabled not in ([True]*6,[False]*6) or state.get('driver_fault')is not False
        or state.get('joint_fault')is not False or state.get('teach_status')!=0
        or state.get('arm_status')not in (0,1) or state.get('ctrl_mode')not in (0,1)
        or state.get('motion_mode')not in (0,1)):
        raise RuntimeError('同步前出现其他故障、示教或混合使能，不自动复位')
    times=state.get('source_times',())
    if len(times)!=16 or any(not math.isfinite(t) or not at<t<=now or now-t>.3 for t in times):
        raise ValueError('同步前必须收到停止后的完整新鲜反馈')
    restart_start(state['joints'])
    if (max(abs(math.degrees(v))for v in state['velocities'])>.5
        or any(max(abs(math.degrees(a-b))for a,b in zip(state[k],reference[k]))>.25
               for k in ('joints','motors'))):
        raise RuntimeError('停止后姿态变化或未静止，不自动同步')
